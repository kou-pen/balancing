#include "balancing/control/estimator/StateEstimator.hpp"

#include <cmath>


namespace balancing {
namespace {
bool finiteAttitude(const ImuAttitude& imu) noexcept
{
    return std::isfinite(imu.pitchRad) && std::isfinite(imu.rollRad) &&
           std::isfinite(imu.pitchRateRadS) && std::isfinite(imu.rollRateRadS) &&
           std::isfinite(imu.yawRateRadS);
}

float convertJointAngle(const LegMotorTransform& motor, unsigned joint,
                        float scale, float motorAngleRad) noexcept
{
    return scale * (motorAngleRad - motor.motorZeroRad[joint]) +
           motor.jointOffsetRad[joint];
}
} // namespace

StateEstimator::StateEstimator(const StateEstimatorConfig& config,ControlDomain domain) noexcept
    : config_{config}, domain_{domain}, odometry_{config.wheels}
{
    for (std::size_t leg = 0; leg < config_.legs.size(); ++leg) {
        const auto& motor = config_.legs[leg].motor;
        legCalibValid_[leg] = LegKinematics::validCalibration(motor);
        // モデル選択は構築時に固定し、周期内で別の幾何へ切り替えない。
        legGeomValid_[leg] = LegKinematics::validMathGeometry(config_.legs[leg]);
        // 実機計算は照合済み六節モデルだけ。人工の円交点fixtureは昇格させない。
        if (domain_==ControlDomain::Physical) {
            legGeomValid_[leg] &= config_.legs[leg].model==LegGeometryModel::CadSixbarCandidate &&
                                  config_.legs[leg].geometryVerified;
        }
        if (legCalibValid_[leg]) {
            const float ratio = motor.drivingTeeth / motor.drivenTeeth;
            for (unsigned joint = 0; joint < 2; ++joint) {
                const float scale = ratio * motor.direction[joint];
                if (!std::isfinite(scale)) {
                    legCalibValid_[leg] = false;
                    legScale_[leg] = {};
                    break;
                }
                legScale_[leg][joint] = scale;
            }
        }
    }
    if (config_.jointRanges) {
        for (std::size_t axis = 0; axis < jointRangeValid_.size(); ++axis) {
            const auto& range = (*config_.jointRanges)[axis];
            jointRangeValid_[axis] = range.verified &&
                                     std::isfinite(range.lowerRad) &&
                                     std::isfinite(range.upperRad) &&
                                     range.lowerRad < range.upperRad;
        }
    }
    // 包絡の直積全体の衝突確認と実測停止余裕は起動設定の責務。
    // 片軸だけ確認済みでは全機構のSafeを作らない。
    const auto& env=config_.mechanism;
    mechanismValid_=domain_==ControlDomain::Physical && env.verified &&
        env.maxObservationAgeUs>0 && config_.jointRanges.has_value();
    if (mechanismValid_) {
        for (unsigned axis=0;axis<4;++axis) {
            const auto& r=(*config_.jointRanges)[axis];
            const auto margin=env.stopTravelRad[axis];
            const auto speed=env.maxJointSpeedRadS[axis];
            mechanismValid_ &= jointRangeValid_[axis] && legCalibValid_[axis/2] &&
                legGeomValid_[axis/2] && std::isfinite(margin) && margin>0 &&
                std::isfinite(speed) && speed>0 &&
                std::isfinite(r.lowerRad+margin) && std::isfinite(r.upperRad-margin) &&
                r.lowerRad+margin<r.upperRad-margin &&
                r.lowerRad+margin>r.lowerRad && r.upperRad-margin<r.upperRad;
        }
    }
}

std::variant<ControlSnapshot, StateEstimateError> StateEstimator::update(
    const StateEstimatorInput& input, std::chrono::microseconds elapsed) noexcept
{
    const std::uint64_t nowUs = input.motors.sampledAtUs;
    if (elapsed.count() <= 0) {
        // Applicationから実測した正の周期間隔だけを採用する。
        // ここで2ms固定とすると実際のジッタを隠すため、固定値とは比較しない。
        return StateEstimateError::InvalidPeriod;
    }

    // 片方のセンサが欠ける周期も車輪の新しいCAN報告は受理しておく。
    // IMU復旧まで放置すると復旧後に複数周期のロータ変位を失うためである。
    odometry_.update(input.motors);
    const auto wheelSnapshot = odometry_.snapshot();
    const ImuAttitude& imu = input.imu;
    if (!imu.valid || !imu.fresh || imu.receivedAtUs > nowUs) {
        return StateEstimateError::ImuUnavailable;
    }
    if (!finiteAttitude(imu)) {
        return StateEstimateError::InvalidImu;
    }

    // RS06生値の入力順はMotorServiceで左A/B・右A/Bに固定されている。
    // 各軸の有効性と受信時刻は元のCAN報告で判断し、経過時間をここで再計算しない。
    std::array<LegState, 2> legs{};
    std::array<std::uint64_t, 4> rsStamps{};
    for (std::size_t leg = 0; leg < legs.size(); ++leg) {
        LegJointState jointState{};
        bool anglesValid = legCalibValid_[leg];
        for (unsigned joint = 0; joint < 2; ++joint) {
            const std::size_t axis = leg * 2 + joint;
            const auto& feedback = input.motors.rs06[axis];
            if (!feedback.fresh || !feedback.latest ||
                feedback.latest->receivedAtUs > nowUs) {
                return StateEstimateError::LegFeedbackUnavailable;
            }
            const float motorAngle = feedback.latest->report.angleRad;
            const float motorRate = feedback.latest->report.velocityRadPerSec;
            rsStamps[axis] = feedback.latest->receivedAtUs;

            if (legCalibValid_[leg] && std::isfinite(motorAngle)) {
                const float q = convertJointAngle(config_.legs[leg].motor, joint,
                                                  legScale_[leg][joint], motorAngle);
                if (std::isfinite(q)) {
                    // checkJointRanges()で再計算を省くため、単軸ごとにキャッシュする。
                    lastJointCache_[axis] = {
                        nowUs, feedback.latest->receivedAtUs, motorAngle, q, true
                    };
                    jointState.angleRad[joint] = q;
                } else {
                    lastJointCache_[axis].valid = false;
                    anglesValid = false;
                }
            } else {
                lastJointCache_[axis].valid = false;
                anglesValid = false;
            }
            jointState.velocityRadS[joint] = legScale_[leg][joint] * motorRate;
        }

        if (!anglesValid || !legGeomValid_[leg] ||
            !std::isfinite(jointState.velocityRadS[0]) ||
            !std::isfinite(jointState.velocityRadS[1])) {
            return leg == 0 ? StateEstimateError::LeftLegUnsolved
                            : StateEstimateError::RightLegUnsolved;
        }
        LegEstimate estimate{};
        const auto solved = LegKinematics::forwardConfiguredPrevalidated(config_.legs[leg], jointState, estimate);
        if (solved != LegSolveError::None) {
            return leg == 0 ? StateEstimateError::LeftLegUnsolved
                            : StateEstimateError::RightLegUnsolved;
        }
        // X前・Z上、正Pitchは前傾。世界鉛直脚は機体座標でθ=Pitch。
        // 角度と角速度を同じ場所で世界鉛直基準へ変換する。
        legs[leg] = {estimate,
                     estimate.thetaBodyRad - imu.pitchRad,
                     estimate.thetaRateRadS - imu.pitchRateRadS};
    }

    std::array<WheelState, 2> wheels{};
    std::array<std::uint64_t, 2> wheelStamps{};
    for (std::size_t axis = 0; axis < wheels.size(); ++axis) {
        const auto& feedback = wheelSnapshot.wheel[axis];
        if (!feedback.fresh || !feedback.latest) {
            return StateEstimateError::WheelFeedbackUnavailable;
        }
        wheels[axis] = {*feedback.latest};
        wheelStamps[axis] = feedback.latest->receivedAtUs;
    }

    // 両車輪の平均は旧C11 LQRの(x_b,dx_b)に相当する数学上の前後状態。
    // 車輪の正方向は起動時の左右校正設定で合わせ済みという前提であり、
    // 物理原点や実タイヤの滑りをここで推測しない。
    const ChassisState chassis{
        0.5f * (wheels[0].motion.positionM + wheels[1].motion.positionM),
        0.5f * (wheels[0].motion.velocityMps + wheels[1].motion.velocityMps)
    };
    return ControlSnapshot{
        nowUs, elapsed, imu.receivedAtUs, rsStamps, wheelStamps,
        {imu.pitchRad, imu.rollRad, imu.pitchRateRadS,
         imu.rollRateRadS, imu.yawRateRadS},
        chassis, legs, wheels, domain_==ControlDomain::Fixture
    };
}

bool StateEstimator::attitudeLimitConfigured() const noexcept
{
    const auto& limit=config_.attitude;
    if (!limit.verified) return domain_==ControlDomain::Fixture;
    // 90°以上の限界は横倒しを許すので、転倒保護の設定として認めない。
    constexpr float kRightAngleRad=1.57079633f;
    return std::isfinite(limit.maxAbsPitchRad) && std::isfinite(limit.maxAbsRollRad) &&
           limit.maxAbsPitchRad>0 && limit.maxAbsPitchRad<kRightAngleRad &&
           limit.maxAbsRollRad>0 && limit.maxAbsRollRad<kRightAngleRad;
}

bool StateEstimator::attitudeLimitExceeded(const BodyState& body) const noexcept
{
    const auto& limit=config_.attitude;
    if (!limit.verified) return false;
    // 非有限の角度・限界も超過側に倒すため、範囲内の条件を否定する。
    return !(std::fabs(body.pitchRad)<=limit.maxAbsPitchRad &&
             std::fabs(body.rollRad)<=limit.maxAbsRollRad);
}

JointRangeResult StateEstimator::checkJointRanges(const MotorFeedbackSnapshot& motors) const noexcept
{
    // 初期ピッチ/ロールや脚長ではなく、校正座標上の実際の関節角だけを評価する。
    // 幾何fixtureの2π正規化前の角度を使い、異なる回転位置を同一視しない。
    if (!config_.jointRanges) return JointRangeResult::NotConfigured;
    bool complete = true;
    for (std::size_t leg = 0; leg < config_.legs.size(); ++leg) {
        for (unsigned joint = 0; joint < 2; ++joint) {
            const std::size_t axis = leg * 2 + joint;
            // 角度範囲だけは単軸で評価可能。相方の欠測や速度の不良で
            // 既知の範囲外を未確認に隠さない。全状態推定は従来の2軸変換を使う。
            const auto& feedback = motors.rs06[axis];
            if (!feedback.fresh || !feedback.latest ||
                feedback.latest->receivedAtUs > motors.sampledAtUs ||
                !legCalibValid_[leg] || !jointRangeValid_[axis]) {
                complete = false;
                continue;
            }
            const float motorAngle = feedback.latest->report.angleRad;
            if (!std::isfinite(motorAngle)) {
                complete = false;
                continue;
            }
            const auto& cached = lastJointCache_[axis];
            const float angle = (cached.valid &&
                                 cached.sampledAtUs == motors.sampledAtUs &&
                                 cached.receivedAtUs == feedback.latest->receivedAtUs &&
                                 cached.motorAngleRad == motorAngle)
                                    ? cached.jointAngleRad
                                    : convertJointAngle(config_.legs[leg].motor, joint,
                                                        legScale_[leg][joint], motorAngle);
            if (!std::isfinite(angle)) {
                complete = false;
                continue;
            }
            const auto& range = (*config_.jointRanges)[axis];
            if (angle < range.lowerRad || angle > range.upperRad) {
                return JointRangeResult::Outside;
            }
        }
    }
    // 他の軸の観測が欠けていても、成立済みの範囲外は隠さない。
    // 範囲内は衝突・制動余裕や全体機構安全の証明ではない。
    return complete ? JointRangeResult::Within : JointRangeResult::Unverified;
}

MechanismSafety StateEstimator::checkMechanismSafety(const MotorFeedbackSnapshot& motors) const noexcept
{
    // 既存角度範囲の逸脱は包絡が未認定でも拒否する。
    if (checkJointRanges(motors)==JointRangeResult::Outside) return MechanismSafety::Unsafe;
    if (!mechanismValid_) return MechanismSafety::Unverified;
    const auto& env=config_.mechanism;
    bool complete=true;
    for (unsigned axis=0;axis<4;++axis) {
        const auto& fb=motors.rs06[axis];
        if (!fb.fresh || !fb.latest || fb.latest->receivedAtUs>motors.sampledAtUs ||
            motors.sampledAtUs-fb.latest->receivedAtUs>env.maxObservationAgeUs) {
            complete=false;
            continue;
        }
        // 推定や逆運動学に依存せず、生モータ角を非正規化の校正座標へ変換。
        const auto q=LegKinematics::motorAngleToJoint(config_.legs[axis/2].motor,
                                                     axis%2,fb.latest->report.angleRad);
        const auto rate=legScale_[axis/2][axis%2]*fb.latest->report.velocityRadPerSec;
        if (!q) { complete=false; continue; }
        const auto& r=(*config_.jointRanges)[axis];
        const float margin=env.stopTravelRad[axis];
        // 停止までの移動方向は制御・外力で変わり得るので両端に余裕を取る。
        // 端の等号も停止余裕消失として拒否。既知の逸脱を他軸欠測で隠さない。
        if (*q<=r.lowerRad+margin || *q>=r.upperRad-margin)
            return MechanismSafety::Unsafe;
        if (!std::isfinite(rate)) { complete=false; continue; }
        if (std::fabs(rate)>env.maxJointSpeedRadS[axis]) return MechanismSafety::Unsafe;
    }
    return complete?MechanismSafety::Safe:MechanismSafety::Unverified;
}

void StateEstimator::reset() noexcept
{
    // MotorServiceが原点世代を更新した明示操作と同期する。
    // 旧世代のコピーだけで新しい原点を作らない。
    odometry_.reset();
    lastJointCache_ = {};
}

} // namespace balancing
