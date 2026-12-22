#include "balancing/app/ControlCycle.hpp"

#include <chrono>
#include <limits>
#include <variant>

namespace balancing {

ControlCycle::ControlCycle(StateEstimator& estimator, RobotSequence& sequence,
                           BalanceControl& control, MotorCommand& converter) noexcept
    : estimator_{estimator}, sequence_{sequence}, control_{control}, converter_{converter}
{
}

void ControlCycle::step(const ControlTickInput& input, ControlTickResult& result) noexcept
{
    result = {};
    using std::chrono::microseconds;
    const auto nowUs = input.observations.motors.sampledAtUs;
    auto observed = input.observedFaults;

    // 初回は上位が実測した時間差だけを使う。TIM7カウントから
    // 2msだったと仮定すると、割り込み滞留によるジッタが隠れる。
    microseconds elapsed = input.firstElapsed;
    if (previousUs_) {
        if (nowUs < *previousUs_) {
            elapsed = microseconds{0};
            observed = observed | FaultFlags::ClockRegression;
        } else if (nowUs == *previousUs_) {
            elapsed = microseconds{0};
            observed = observed | FaultFlags::ControlTiming;
        } else {
            const auto delta = nowUs - *previousUs_;
            // 旧C11の保護条件は「BALANCING中の6ms以上の更新停止」。
            // DISARMEDの保守停止や起動待ちで新しいFAULTを作らない。
            if (sequence_.state() == RobotState::Balancing && delta >= 6000u) {
                observed = observed | FaultFlags::ControlTiming;
            }
            if (delta > static_cast<std::uint64_t>(
                             std::numeric_limits<microseconds::rep>::max())) {
                elapsed = microseconds{0};
                observed = observed | FaultFlags::ControlTiming;
            } else {
                elapsed = microseconds{static_cast<microseconds::rep>(delta)};
            }
        }
    }

    // 時計逆行時に基準時刻を巻き戻すと、以後のサンプルの旧/新が入れ替わる。
    if (!previousUs_ || nowUs > *previousUs_) {
        previousUs_ = nowUs;
    }

    const auto estimated = estimator_.update(input.observations, elapsed);
    if (const auto* snapshot = std::get_if<ControlSnapshot>(&estimated)) {
        result.estimate = *snapshot;
    } else {
        result.estimateError = std::get<StateEstimateError>(estimated);
    }

    // 転倒後も駆動し続けないための保護。BALANCING中だけFAULTにする。
    // 初期姿勢をARM拒否に使わず（MOTOR-151）、倒れたままのCLEAR_FAULTも妨げない。
    // 傾いたままARMされても、最初の数値指令を作る前の周期でここに到達して止まる。
    if (sequence_.state()==RobotState::Balancing && result.estimate &&
        estimator_.attitudeLimitExceeded(result.estimate->body))
        observed=observed|FaultFlags::AttitudeLimit;

    RobotSequenceInput decision{};
    decision.operations = input.operations;
    decision.rs06 = input.armFeedback;
    decision.interlocks = input.interlocks;
    decision.observedFaults = observed;

    // 校正未確認・1軸欠損などで推定器が値を返さないなら、
    // 外部がreadyを誤設定しても現在の周期でARMを受理しない。
    const bool hasEstimate = result.estimate.has_value();
    decision.interlocks.imuReady &= hasEstimate;
    decision.interlocks.motorsReady &= hasEstimate;
    decision.interlocks.driveLimitsVerified &= converter_.hasVerifiedConfiguration() &&
        hasEstimate && converter_.acceptsDomain(result.estimate->fixtureOnly) &&
        estimator_.attitudeLimitConfigured(); // 設定の有無だけ。現在の傾きは見ない

    // 明示設定された関節範囲は上流の機構安全入力を拒否側にだけ補強する。
    // 不完全な設定や欠測で旧Safeを引き継がない。範囲内からSafeは作らない。
    // 未設定は既存機構判定を維持（通常FWはUnverified、従来SILは人工入力）。
    const auto jointRange=estimator_.checkJointRanges(input.observations.motors);
    if (jointRange==JointRangeResult::Outside)
        decision.interlocks.mechanism=MechanismSafety::Unsafe;
    else if (jointRange==JointRangeResult::Unverified &&
             decision.interlocks.mechanism==MechanismSafety::Safe)
        decision.interlocks.mechanism=MechanismSafety::Unverified;

    // 実機用途では認定済み停止包絡を独立に要求する。上位のSafeを
    // そのまま採用せず、外部Unsafeは包絡内でも拒否する。
    // SILの人工interlockは既存のまま。未認定包絡で非ゼロ指令は成立しない。
    if (estimator_.isPhysical()) {
        const auto safety=estimator_.checkMechanismSafety(input.observations.motors);
        if (decision.interlocks.mechanism!=MechanismSafety::Unsafe)
            decision.interlocks.mechanism=safety;
    }

    result.mechanism=decision.interlocks.mechanism;
    const auto before = sequence_.state();
    if (before == RobotState::Fault && decision.operations.clearFault) {
        // 解除は非駆動への遷移。推定・校正・機構安全は次のARMで検査する。
        // 上位の停止送達確認と現在の実故障・電源状態は省略しない。
        decision.operations.clearFaultAuthorized &=
            observed==FaultFlags::None && !decision.operations.disarm &&
            !decision.rs06.stopPending && decision.interlocks.powerReady;
    }
    if (before == RobotState::Disarmed && input.operations.arm && hasEstimate) {
        // ARM直前の現左右脚長を1回捕捉する（MOTOR-159）。
        // モータが有効化された後に目標を上書きしてはならない。
        if (!control_.initialize(*result.estimate)) {
            decision.interlocks.modelVerified = false;
        }
    }

    std::optional<BalanceControlOutput> torques{};
    std::optional<MotorCommandPreview> preview{};
    // E-STOPなど既知故障、DISARM指示があれば計算候補を作る必要がない。
    // FAULT原因へ無関係な数値演算失敗を追加しないため、状態機械へ直行する。
    if (before == RobotState::Balancing && hasEstimate &&
        observed == FaultFlags::None && !input.operations.disarm) {
        // RobotSequenceを一周期に2回更新しないよう、数値計算の成否を
        // 先に得て同周期のobservedFaultsに合成する。MotorCommandは送信しない。
        auto reference=input.target;
        if (input.movingTarget) {
            const auto& target=*input.movingTarget;
            reference.forwardVelocityMps=target.speed_m_s;
            reference.yawRateRadS=target.yaw_rate_rad_s;
            const auto measured=result.estimate->chassis.positionM;
            // 飽和中に位置基準を無限に積分せず、停止時は段差なく収束させる。
            movingPositionM_=control_.advancePositionReference(movingPositionM_.value_or(measured),
                measured,target.speed_m_s,static_cast<float>(elapsed.count())*1e-6f);
            reference.positionM=movingPositionM_.value_or(std::numeric_limits<float>::quiet_NaN());
        } else movingPositionM_.reset();
        result.appliedReference=reference;
        torques = control_.compute(*result.estimate, reference);
        if (torques) {
            const auto candidate = converter_.evaluate(*torques);
            if (candidate.status == CommandStatus::Ready ||
                candidate.status == CommandStatus::Saturated) {
                preview = candidate;
            }
        }
        if (!torques || !preview) {
            decision.observedFaults = decision.observedFaults | FaultFlags::ExternalFault;
        }
    }

    result.sequence = sequence_.update(decision, nowUs);
    result.observedFaults = decision.observedFaults;
    if (result.sequence.desiredMotorState == DesiredMotorState::DriveAllowed) {
        // 用途付き候補を返す。CANへの配送と送達期限はDriveExecutionが所有する。
        result.mathematicalTorques = torques;
        result.motorCommandPreview = preview;
    } else if (result.sequence.state == RobotState::Disarmed ||
               result.sequence.state == RobotState::Fault) {
        // 非駆動状態の古いYaw積分・前回ARMの脚長目標を残さない。
        control_.reset();
        movingPositionM_.reset();
        result.appliedReference.reset();
    }
}

ControlTickResult ControlCycle::step(const ControlTickInput& input) noexcept
{
    ControlTickResult result{};
    step(input, result);
    return result;
}

} // namespace balancing
