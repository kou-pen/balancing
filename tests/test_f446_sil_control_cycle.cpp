#include "balancing/app/RobotSequence.hpp"
#include "balancing/control/controller/BalanceControl.hpp"
#include "balancing/control/controller/MotorCommand.hpp"
#include "balancing/control/estimator/StateEstimator.hpp"
#include "balancing/app/ControlCycle.hpp"
#include "balancing/communication/can/MotorFramePlan.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <variant>

using namespace balancing;
using namespace std::chrono_literals;

namespace {

// 全ての値は数値SIL専用。実機の半径・LQR K_300・脚CAD・安全閾値ではない。
constexpr float kPi = 3.14159265358979323846f;

StateEstimatorConfig estimatorFixture()
{
    StateEstimatorConfig c{};
    for (auto& leg : c.legs) {
        leg.motor = {{0, 0}, {0, 0}, {1, 1}, 1, 1, true};
        leg.fixture = {0.2f, 0.15f, 0.15f, 0.25f, 0.25f, 0.02f, 0.01f, -1};
    }
    c.wheels = {{{0.1f, 10.0f, 1.0f, true}, {0.1f, 10.0f, -1.0f, true}}};
    return c;
}

BalanceControlConfig controlFixture()
{
    BalanceControlConfig c{};
    c.lqr.verified = true; // ホスト内の数学fixture検査のみを表す。
    c.lqr.max_position_error_m = 0.2f;
    c.lqr.gain[LqrWheelTotal][LqrPitch] = 2.0f;
    c.lqr.gain[LqrWheelTotal][LqrPosition] = 1.0f;
    c.lqr.gain[LqrHipTotal][LqrPitch] = 3.0f;
    c.legPd = {100.0f, 10.0f, 2.0f, 0.5f, 4.0f, true};
    c.yawPi = {3.0f, 4.0f, 2.0f, true};
    c.wheelTorqueLimitNm = {5.0f, 5.0f};
    return c;
}

MotorCommandConfig motorFixture()
{
    // モータ/車輪の換算比と6軸上限はホスト内の人工値。実機定数ではない。
    MotorCommandConfig config{};
    for (auto& axis : config.rs06) {
        axis = {1.0f, 1.0f, 4.0f, true};
    }
    config.c620={{{0.5f,1.0f,10.0f,true},{0.5f,-1.0f,10.0f,true}}};
    return config;
}

struct ObservationFixture {
    // 人工の静止ロータ報告を1msごとに供給する。制御周期が欠落しても
    // センサ報告自体は継続したケースを独立に再現する。
    std::array<C620Motor, 2> wheels{C620Motor{{4000, true}}, C620Motor{{4000, true}}};
    std::optional<std::uint64_t> last{};
    StateEstimatorInput observation(std::uint64_t atUs)
    {
        StateEstimatorInput input{};
        input.imu = {atUs, 0.1f, 0.0f, 0.0f, 0.0f, 0.0f, true, true};
        input.motors.sampledAtUs = atUs;
        for (std::size_t i = 0; i < 4; ++i) {
            input.motors.rs06[i].latest = Rs06FeedbackSample{
                Rs06StateReport{static_cast<std::uint8_t>(i + 1), 0xa6,
                                Rs06Report::Status, Rs06Mode::Running, 0,
                                -kPi / 2.0f, 0.0f, 0.0f, 30.0f},
                atUs};
            input.motors.rs06[i].fresh = true;
        }
        auto feed = [&](std::uint64_t stamp) {
            for (std::size_t i = 0; i < 2; ++i) {
                wheels[i].onFeedback(C620Feedback{static_cast<std::uint8_t>(i + 1), 1000, 0, 0, 30}, stamp);
            }
        };
        if (last && atUs > *last) {
            for (auto stamp = *last + 1000; stamp < atUs; stamp += 1000) feed(stamp);
        }
        feed(atUs);
        last = atUs;
        for (std::size_t i = 0; i < 2; ++i) input.motors.c620[i] = wheels[i].feedback(atUs);
        return input;
    }
};

// SILだけで作る仮想安全状態。物理モデルの実機検証結果を主張しない。
// RobotSequenceそのもののロジックをホストで通すための入力であり、
// どのフレームもMotorServiceやCanPortには送らない。
RobotSequenceInput simulatedInterlocks()
{
    RobotSequenceInput input{};
    input.interlocks = {true, true, true, true, true, true, MechanismSafety::Safe};
    return input;
}

void testControllerMathAndReset()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    auto output = estimator.update(samples.observation(2000), 2000us);
    assert(std::holds_alternative<ControlSnapshot>(output));
    auto snapshot = std::get<ControlSnapshot>(output);
    assert(snapshot.fixtureOnly);
    BalanceControl control{controlFixture()};
    assert(!control.compute(snapshot, {}).has_value()); // ARM前の目標は未取得
    assert(control.initialize(snapshot));

    BalanceReference reference{};
    reference.positionM = snapshot.chassis.positionM;
    reference.yawRateRadS = 1.0f;
    auto computed = control.compute(snapshot, reference);
    assert(computed);
    assert(computed->fixtureOnly);
    // pitch=0.1radなので、T_w=-2*0.1=-0.2Nm、T_p=-3*0.1=-0.3Nm。
    assert(std::fabs(computed->wheelBalanceTotalNm + 0.2f) < 1e-6f);
    assert(std::fabs(computed->jointTorqueNm[0]) > 0.01f);
    assert(std::fabs(computed->wheelTorqueNm[0] +
                     computed->wheelTorqueNm[1] + 0.2f) < 1e-5f);
    // 非ゼロ平衡点で誤差ゼロなら u_eq だけを出す。
    auto equilibrium=controlFixture();
    equilibrium.lqr.equilibrium_theta_rad=snapshot.legs[0].thetaVerticalRad;
    equilibrium.lqr.equilibrium_pitch_rad=snapshot.body.pitchRad;
    equilibrium.lqr.gain[LqrWheelTotal][LqrTheta]=10;
    equilibrium.lqr.equilibrium={0.6f,0.2f};
    BalanceControl eq{equilibrium}; assert(eq.initialize(snapshot));
    auto steady=eq.compute(snapshot,{snapshot.chassis.positionM,0,0});
    assert(steady && std::fabs(steady->wheelBalanceTotalNm-0.6f)<1e-6f);
    auto feedforward=equilibrium; feedforward.lqr.gain={};
    BalanceControl ff{feedforward}; assert(ff.initialize(snapshot));
    const auto expected=ff.compute(snapshot,{snapshot.chassis.positionM,0,0});
    assert(expected && steady->jointTorqueNm==expected->jointTorqueNm);
    float ref=0;
    for (int i=0;i<1000;++i) {
        ref=*eq.advancePositionReference(ref,0,1,0.002f);
        assert(std::fabs(ref)<=0.200001f);
    }
    const float before=ref;
    ref=*eq.advancePositionReference(ref,0,0,0.002f);
    assert(std::fabs(ref-before)<1e-6f);
    for (int i=0;i<1000;++i) ref=*eq.advancePositionReference(ref,0,0,0.002f);
    assert(std::fabs(ref-before)<1e-6f);
    // 停止中に外乱で押されても(limit内)目標位置を固定保持し、LQR復元力を保つ。
    float holdRef = 0.0f;
    for (int i=0;i<1000;++i) {
        holdRef=*eq.advancePositionReference(holdRef,0.05f,0.0f,0.002f);
    }
    assert(std::fabs(holdRef)<1e-6f);
    // limit超過時のみ [measured - limit, measured + limit] にクランプする。
    holdRef=*eq.advancePositionReference(0.0f,0.50f,0.0f,0.002f);
    assert(std::fabs(holdRef-0.30f)<1e-5f);
    // Yawは倒立を確保した左右残余の中だけで割り当てる。
    assert(computed->wheelTorqueNm[0] >= -5.0f);
    assert(computed->wheelTorqueNm[1] <= 5.0f);
    assert(computed->yawAppliedNm > 0.0f);

    reference.yawRateRadS = 10.0f;
    computed = control.compute(snapshot, reference);
    assert(computed && computed->yawIntegralFrozen && computed->wheelSaturated);
    assert(computed->wheelTorqueNm[0] >= -5.0f);
    assert(computed->wheelTorqueNm[1] <= 5.0f);

    control.reset();
    assert(!control.compute(snapshot, reference));
    auto invalid = controlFixture();
    invalid.lqr.verified = false;
    BalanceControl unverified{invalid};
    assert(!unverified.initialize(snapshot));
    assert(!unverified.compute(snapshot, reference)); // ゲイン未検証なら数学出力なし
}

// 数学試験専用。実機の力曲線・取付点を意味しない。
bool fixtureAssist(const ControlSnapshot& state, std::array<float,4>& torque) noexcept
{
    if (state.sampledAtUs == 8000) return false;
    torque = {0.2f, -0.3f, state.body.pitchRad, -10.0f};
    return true;
}

bool incompleteAssist(const ControlSnapshot&, std::array<float,4>& torque) noexcept
{
    torque[0] = 0.0f;
    return true; // 残り3軸を書き忘れる異常
}

bool invalidAssist(const ControlSnapshot&, std::array<float,4>& torque) noexcept
{
    torque = {0.0f, 0.0f, 0.0f, std::numeric_limits<float>::infinity()};
    return true;
}

bool overflowAssist(const ControlSnapshot&, std::array<float,4>& torque) noexcept
{
    torque = {-std::numeric_limits<float>::max(), 0.0f, 0.0f, 0.0f};
    return true;
}

void testGasCylinderCompensation()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    const auto snapshot = std::get<ControlSnapshot>(
        estimator.update(samples.observation(2000), 2000us));
    BalanceControl baseline{controlFixture()};
    assert(baseline.initialize(snapshot));
    const auto expected = baseline.compute(snapshot, {});
    assert(expected);

    // 未装着では不正な関数を指定しても呼ばず、従来値を完全に保持する。
    auto cfg = controlFixture();
    cfg.gasCylinder = {false, false, invalidAssist};
    BalanceControl absent{cfg};
    assert(absent.initialize(snapshot));
    const auto unchanged = absent.compute(snapshot, {});
    assert(unchanged && unchanged->jointTorqueNm == expected->jointTorqueNm);
    assert(unchanged->wheelTorqueNm == expected->wheelTorqueNm);

    cfg.gasCylinder = {true, false, fixtureAssist};
    BalanceControl unverified{cfg};
    assert(!unverified.initialize(snapshot));
    assert(!unverified.compute(snapshot, {}));
    cfg.gasCylinder = {true, true, nullptr};
    BalanceControl missing{cfg};
    assert(!missing.initialize(snapshot));
    assert(!missing.compute(snapshot, {}));

    cfg.gasCylinder = {true, true, fixtureAssist};
    BalanceControl installed{cfg};
    assert(installed.initialize(snapshot));
    const auto actual = installed.compute(snapshot, {});
    assert(actual && actual->fixtureOnly);
    std::array<float,4> assistance{};
    assert(fixtureAssist(snapshot, assistance));
    for (std::size_t axis = 0; axis < 4; ++axis) {
        assert(std::fabs(actual->jointTorqueNm[axis] -
                         (expected->jointTorqueNm[axis] - assistance[axis])) < 1e-6f);
    }
    assert(actual->wheelTorqueNm == expected->wheelTorqueNm);
    MotorCommand converter{motorFixture()};
    const auto limited = converter.evaluate(*actual);
    assert(limited.status == CommandStatus::Saturated);
    assert(limited.rs06[3].saturated);
    assert(std::fabs(limited.rs06[3].limitedMotorTorqueNm) == 4.0f);

    // 不完全な出力、非有限値、有限値同士の差引オーバーフローは全出力拒否。
    for (auto model : {incompleteAssist, invalidAssist, overflowAssist}) {
        cfg.gasCylinder = {true, true, model};
        BalanceControl invalid{cfg};
        auto artificial = snapshot;
        artificial.legs[0].mechanism.lengthJacobianM[0] = 1e37f;
        assert(invalid.initialize(artificial));
        assert(!invalid.compute(artificial, {}));
        assert(!invalid.compute(snapshot, {})); // 失敗後は再初期化が必要
    }
}

void testGasCylinderFailureStopsCurrentCycle()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    auto cfg = controlFixture();
    cfg.gasCylinder = {true, true, fixtureAssist};
    BalanceControl control{cfg};
    RobotSequence sequence{{2000000, true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    tick.operations.arm = false;
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    assert(cycle.step(tick).sequence.state == RobotState::Balancing);
    tick.observations = samples.observation(6000);
    result = cycle.step(tick);
    assert(result.mathematicalTorques && result.motorCommandPreview);
    tick.observations = samples.observation(8000); // モデル失敗
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.mathematicalTorques && !result.motorCommandPreview);
    assert(sequence.currentFault()->primaryCause == FaultFlags::ExternalFault);
    tick.observations = samples.observation(10000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(!result.mathematicalTorques && !result.motorCommandPreview);
}

void testHostOnly500HzPipeline()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl balance{controlFixture()};
    RobotSequence sequence{{50000, true}}; // 期限50msは人工SIL値。実機の期限ではない。

    // 初周期はセンサ・CANを「同じ時刻のコピー」として確定し、運転停止。
    auto source = samples.observation(2000);
    auto state = estimator.update(source, 2000us);
    assert(std::holds_alternative<ControlSnapshot>(state));
    auto snapshot = std::get<ControlSnapshot>(state);
    auto input = simulatedInterlocks();
    assert(sequence.update(input, source.motors.sampledAtUs).state == RobotState::Disarmed);

    // ARMエッジより前に左右の実測脚長を固定目標として取得する。
    assert(balance.initialize(snapshot));
    input.operations.arm = true;
    auto result = sequence.update(input, 4000);
    assert(result.state == RobotState::Arming);
    assert(result.desiredMotorState == DesiredMotorState::EnableRs06);
    input.operations.arm = false;

    // 4軸のTx完了+新規応答を「模擬済み」の入力で渡す。
    input.rs06.session = result.armSession;
    input.rs06.axes.fill(Rs06ArmStatus::Confirmed);
    result = sequence.update(input, 6000);
    assert(result.state == RobotState::Balancing);
    assert(result.desiredMotorState == DesiredMotorState::DriveAllowed);

    // 制御計算は駆動命令ではない。SILではMotorCommand/CanPortを持たない。
    source = samples.observation(8000);
    state = estimator.update(source, 2000us);
    assert(std::holds_alternative<ControlSnapshot>(state));
    snapshot = std::get<ControlSnapshot>(state);
    assert(sequence.update(input, 8000).state == RobotState::Balancing);
    const auto torque = balance.compute(snapshot, {0.0f, 0.0f, 0.0f});
    assert(torque && torque->fixtureOnly);
    assert(torque->wheelBalanceTotalNm < 0.0f);

    // RS06 1軸の鮮度が落ちた周期は推定結果を欠損扱いにし、
    // RobotSequenceが同周期にInterlockLostをラッチする。
    source = samples.observation(10000);
    source.motors.rs06[3].fresh = false;
    state = estimator.update(source, 2000us);
    assert(std::holds_alternative<StateEstimateError>(state));
    input.interlocks.motorsReady = false;
    result = sequence.update(input, 10000);
    assert(result.state == RobotState::Fault);
    assert(result.desiredMotorState == DesiredMotorState::StopAll);
    balance.reset();
    assert(!balance.compute(snapshot, {}));
    assert(sequence.currentFault()->primaryCause == FaultFlags::InterlockLost);

    // 受信が戻っても自動再ARMしない。CLEAR_FAULTには明示許可が必要。
    input.interlocks.motorsReady = true;
    source = samples.observation(12000);
    input.operations.clearFault = true;
    result = sequence.update(input, 12000);
    assert(result.state == RobotState::Fault);
    input.operations.clearFaultAuthorized = true;
    result = sequence.update(input, 14000);
    assert(result.state == RobotState::Disarmed);
    assert(result.desiredMotorState == DesiredMotorState::StopAll);
}

void testClearFaultNeedsCurrentRecoveryConditions()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{50000,true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator,sequence,control,converter};
    ControlTickInput tick{};
    tick.interlocks=simulatedInterlocks().interlocks;
    tick.firstElapsed=2000us;
    tick.observations=samples.observation(2000);
    tick.observedFaults=FaultFlags::EmergencyStop;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.observedFaults=FaultFlags::None;
    tick.operations.clearFault=true;
    tick.operations.clearFaultAuthorized=false;
    tick.observations=samples.observation(4000);
    tick.observations.imu.fresh=false;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.operations.clearFaultAuthorized=true;
    tick.observedFaults=FaultFlags::BusOff;
    tick.observations=samples.observation(6000);
    tick.interlocks.mechanism=MechanismSafety::Unverified;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.observedFaults=FaultFlags::None;
    tick.observations=samples.observation(8000);
    tick.interlocks.mechanism=MechanismSafety::Safe;
    tick.interlocks.powerReady=false;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.observations=samples.observation(10000);
    tick.interlocks.powerReady=true;
    tick.armFeedback.stopPending=true;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.observations=samples.observation(12000);
    tick.armFeedback.stopPending=false;
    tick.operations.disarm=true;
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.observations=samples.observation(14000);
    tick.operations.disarm=false;
    tick.operations.arm=true; // 同周期ARMは再開に流用しない
    tick.observations.imu.fresh=false;
    tick.interlocks.calibrationVerified=false;
    tick.interlocks.modelVerified=false;
    tick.interlocks.driveLimitsVerified=false;
    tick.interlocks.mechanism=MechanismSafety::Unverified;
    const auto recovered=cycle.step(tick);
    assert(recovered.sequence.state==RobotState::Disarmed);
    assert(recovered.sequence.desiredMotorState==DesiredMotorState::StopAll);
    assert(!recovered.motorCommandPreview && sequence.lastResolvedFault());
    tick.operations.clearFault=false;
    tick.observations=samples.observation(16000);
    assert(cycle.step(tick).sequence.state==RobotState::Disarmed);
}

void testJointRangeVetoDoesNotAuthorizeDrive()
{
    auto config=estimatorFixture();
    // 人工範囲だけを設定し、既存の独立機構安全判定とは区別する。
    config.jointRanges.emplace();
    for(auto& range:*config.jointRanges) range={-2,-1,true};
    StateEstimator estimator{config};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{50000,true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator,sequence,control,converter};
    ObservationFixture samples;
    ControlTickInput tick{};
    tick.firstElapsed=2000us;
    tick.interlocks=simulatedInterlocks().interlocks;
    tick.interlocks.mechanism=MechanismSafety::Unverified;
    tick.operations.arm=true;
    tick.observations=samples.observation(2000);
    // 4軸の範囲内だけではSafeにならず、ARMINGのまま。
    auto result=cycle.step(tick);
    assert(result.sequence.state==RobotState::Arming);
    tick.operations.arm=false;
    tick.armFeedback.session=result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations=samples.observation(4000);
    assert(cycle.step(tick).sequence.state==RobotState::Arming);
    // 独立した機構安全の人工確認が別に成立した場合のみ進む。
    tick.interlocks.mechanism=MechanismSafety::Safe;
    tick.observations=samples.observation(6000);
    assert(cycle.step(tick).sequence.state==RobotState::Balancing);
    tick.observations=samples.observation(8000);
    assert(cycle.step(tick).motorCommandPreview);
    tick.observations=samples.observation(10000);
    tick.observations.motors.rs06[3].latest->report.angleRad=-0.9f;
    result=cycle.step(tick);
    assert(result.estimate); // 推定が成功しても範囲外なら旧Safe入力を上書き
    assert(result.sequence.state==RobotState::Fault &&
           result.sequence.desiredMotorState==DesiredMotorState::StopAll);
    assert(!result.motorCommandPreview);
    assert(sequence.currentFault()->primaryCause==FaultFlags::MechanismUnsafe);
    // 範囲外でも停止状態へ明示解除できるが、ARMは引き続き禁止。
    tick.operations.clearFault=false;
    tick.observations=samples.observation(12000);
    assert(cycle.step(tick).sequence.state==RobotState::Fault);
    tick.operations.clearFault=true; tick.operations.clearFaultAuthorized=true;
    tick.observations=samples.observation(14000);
    tick.observations.motors.rs06[3].latest->report.angleRad=-0.9f;
    assert(cycle.step(tick).sequence.state==RobotState::Disarmed);
    tick.operations.clearFault=false; tick.operations.arm=true;
    tick.observations=samples.observation(16000);
    tick.observations.motors.rs06[3].latest->report.angleRad=-0.9f;
    assert(cycle.step(tick).sequence.state==RobotState::Disarmed);
    // 明示した範囲設定の一部が未検証でも、上位のSafeだけでは駆動へ進まない。
    (*config.jointRanges)[3].verified=false;
    StateEstimator partial{config};
    BalanceControl secondControl{controlFixture()};
    RobotSequence secondSequence{{50000,true}};
    ControlCycle second{partial,secondSequence,secondControl,converter};
    ObservationFixture secondSamples;
    tick={};
    tick.firstElapsed=2000us;
    tick.interlocks=simulatedInterlocks().interlocks;
    tick.operations.arm=true;
    tick.observations=secondSamples.observation(2000);
    result=second.step(tick);
    assert(result.sequence.state==RobotState::Arming);
    tick.operations.arm=false;
    tick.armFeedback.session=result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations=secondSamples.observation(4000);
    assert(second.step(tick).sequence.state==RobotState::Arming);
}

// 転倒保護。30°は人工プラントの安全性を示す値ではなく、境界と状態遷移だけを検査する。
void testAttitudeLimitStopsBalancingOnly()
{
    auto config=estimatorFixture();
    config.attitude.verified=true;
    const float limit=config.attitude.maxAbsPitchRad;
    assert(std::fabs(limit-kPi/6)<1e-6f && config.attitude.maxAbsRollRad==limit);
    const float over=std::nextafter(limit,1.0f);
    struct Case { float pitch,roll; bool stops; };
    // 前後・左右の各方向。限界ちょうどは運転継続、次の浮動小数点値から停止。
    for (const auto& c : {Case{limit,0,false},Case{-limit,0,false},Case{0,limit,false},Case{0,-limit,false},
                          Case{over,0,true},Case{-over,0,true},Case{0,over,true},Case{0,-over,true},
                          Case{3.0f,0,true}}) {
        StateEstimator estimator{config};
        BalanceControl control{controlFixture()};
        RobotSequence sequence{{50000,true}};
        MotorCommand converter{motorFixture()};
        ControlCycle cycle{estimator,sequence,control,converter};
        ObservationFixture samples;
        std::uint64_t us=0;
        ControlTickInput tick{};
        tick.firstElapsed=2000us;
        tick.interlocks=simulatedInterlocks().interlocks;
        const auto step=[&](float pitch,float roll) {
            tick.observations=samples.observation(us+=2000);
            tick.observations.imu.pitchRad=pitch;
            tick.observations.imu.rollRad=roll;
            return cycle.step(tick);
        };
        tick.operations.arm=true;
        auto result=step(0,0);
        assert(result.sequence.state==RobotState::Arming);
        tick.operations.arm=false;
        tick.armFeedback.session=result.sequence.armSession;
        tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
        assert(step(0,0).sequence.state==RobotState::Balancing);
        assert(step(0,0).motorCommandPreview);
        result=step(c.pitch,c.roll);
        assert(result.estimate); // 推定は成立。欠測によるFAULTと区別する。
        if (!c.stops) {
            assert(result.sequence.state==RobotState::Balancing);
            continue;
        }
        assert(result.sequence.state==RobotState::Fault &&
               result.sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!result.mathematicalTorques && !result.motorCommandPreview);
        assert(sequence.currentFault()->primaryCause==FaultFlags::AttitudeLimit);
        assert(sequence.currentFault()->triggerFlags==FaultFlags::AttitudeLimit);
        // 起こしただけでは再開しない。倒れたままでも停止状態への明示解除はできる。
        assert(step(0,0).sequence.state==RobotState::Fault);
        tick.operations.clearFault=tick.operations.clearFaultAuthorized=true;
        assert(step(c.pitch,c.roll).sequence.state==RobotState::Disarmed);
        // MOTOR-151: 傾いていてもARMは拒否しない。非ゼロ指令を作る前に止まる。
        tick.operations.clearFault=tick.operations.clearFaultAuthorized=false;
        tick.operations.arm=true;
        result=step(c.pitch,c.roll);
        assert(result.sequence.state==RobotState::Arming);
        tick.operations.arm=false;
        tick.armFeedback.session=result.sequence.armSession;
        result=step(c.pitch,c.roll);
        assert(result.sequence.state==RobotState::Balancing && !result.motorCommandPreview);
        result=step(c.pitch,c.roll);
        assert(result.sequence.state==RobotState::Fault && !result.motorCommandPreview);
        assert(sequence.currentFault()->primaryCause==FaultFlags::AttitudeLimit);
    }
    // 採用したのに数値が不正なら、判定なしで駆動せずARMを拒否する。
    for (float bad : {0.0f,-limit,kPi/2+0.01f,std::numeric_limits<float>::quiet_NaN()}) {
        auto invalid=config;
        invalid.attitude.maxAbsRollRad=bad;
        StateEstimator estimator{invalid};
        BalanceControl control{controlFixture()};
        RobotSequence sequence{{50000,true}};
        MotorCommand converter{motorFixture()};
        ControlCycle cycle{estimator,sequence,control,converter};
        ObservationFixture samples;
        ControlTickInput tick{};
        tick.firstElapsed=2000us;
        tick.interlocks=simulatedInterlocks().interlocks;
        tick.operations.arm=true;
        tick.observations=samples.observation(2000);
        const auto result=cycle.step(tick);
        assert(result.estimate && result.sequence.state==RobotState::Disarmed);
    }
}

void testEstimatorFailurePreventsControl()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl balance{controlFixture()};
    auto source = samples.observation(2000);
    source.imu.fresh = false;
    auto result = estimator.update(source, 2000us);
    assert(std::holds_alternative<StateEstimateError>(result));
    assert(!std::get_if<ControlSnapshot>(&result)); // 古い制御値にfallbackしない
    // 運用コードはStateEstimateErrorだけを受け取り、物理トルクを生成しない。
    assert(!balance.compute(ControlSnapshot{}, {}));
}


void testEndToEnd500HzSilRunner()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{2000000, true}}; // 2sはSILだけの期限。実機値ではない。
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    assert(!result.mathematicalTorques);
    tick.operations.arm = false;

    // CAN完了と応答の成立をSIL入力として別途模擬し、ARMセッションを保つ。
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Balancing);
    assert(!result.mathematicalTorques); // 初回の遷移周期に非ゼロ指令は作らない

    // 仮想時計の2ms周期で100回、同じ順番で推定→状態→数学トルクを実行。
    for (std::uint64_t nowUs = 6000; nowUs <= 204000; nowUs += 2000) {
        tick.observations = samples.observation(nowUs);
        result = cycle.step(tick);
        assert(result.sequence.state == RobotState::Balancing);
        assert(result.estimate && result.estimate->elapsed == 2000us);
        assert(result.mathematicalTorques && result.mathematicalTorques->fixtureOnly);
        // 実数学制御の値をモータ軸[Nm]・車輪電流[A]まで変換する。
        // どれもfixtureOnly=trueで、CAN送信可能なフレームにはならない。
        assert(result.motorCommandPreview && result.motorCommandPreview->fixtureOnly);
        const auto command = *result.motorCommandPreview;
        assert(command.status == CommandStatus::Ready ||
               command.status == CommandStatus::Saturated);
        assert(std::isfinite(command.rs06[0].limitedMotorTorqueNm));
        assert(std::isfinite(command.c620[0].limitedCurrentA));
    }

    // 3周期分（6ms）の欠落でControlTimingをラッチし、その周期の数値出力を捨てる。
    tick.observations = samples.observation(210000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.mathematicalTorques);
    assert(!result.motorCommandPreview);
    assert(sequence.currentFault()->primaryCause == FaultFlags::ControlTiming);

    // 故障原因が解消しても自動復帰しない。
    tick.observations = samples.observation(212000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(!result.mathematicalTorques);
}

void testSilSensorFaultAndClockRegression()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    tick.operations.arm = false;
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Balancing);

    // 現周期の推定に欠損があるなら、外部のready=trueを鵜呑みにしない。
    tick.observations = samples.observation(6000);
    tick.observations.motors.rs06[3].fresh = false;
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(!result.estimate && result.estimateError);
    assert(!result.mathematicalTorques);
    assert(!result.motorCommandPreview);
    assert(sequence.currentFault()->primaryCause == FaultFlags::InterlockLost);

    StateEstimator secondEstimator{estimatorFixture()};
    BalanceControl secondControl{controlFixture()};
    RobotSequence secondSequence{{2000000, true}};
    MotorCommand secondConverter{motorFixture()};
    ControlCycle second{secondEstimator, secondSequence, secondControl, secondConverter};
    ObservationFixture secondSamples;
    tick = {};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.observations = secondSamples.observation(4000);
    assert(second.step(tick).sequence.state == RobotState::Disarmed);
    tick.observations = secondSamples.observation(2000); // 時計逆行を試験
    result = second.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(sequence.currentFault()); // 別インスタンスのFAULTを消していない
    assert(secondSequence.currentFault()->primaryCause == FaultFlags::ClockRegression);
}

void testMotorConversionFailureTriggersSameCycleFault()
{
    ObservationFixture samples;
    // 係数自体は有限だが変換先floatの範囲を超える人工値を注入する。
    // 数学ControlOutputが成功しても、この周期の機構指令候補は捨てる。
    auto conversion = motorFixture();
    conversion.c620[0].wheelTorqueNmPerAmp =
        std::numeric_limits<float>::denorm_min();
    MotorCommand converter{conversion};
    assert(converter.hasVerifiedConfiguration());
    StateEstimator estimator{estimatorFixture()};
    BalanceControl balance{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    ControlCycle cycle{estimator, sequence, balance, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    tick.operations.arm = false;
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Balancing);
    tick.observations = samples.observation(6000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.mathematicalTorques && !result.motorCommandPreview);
    assert(sequence.currentFault()->primaryCause == FaultFlags::ExternalFault);
}

// 上位の人工interlockが全てtrueでも、固定制御設定の不備が
// RS06 Enableを開始する前に拒否されることを確認する。
// 物理ゲイン・許容範囲の新規判定は追加しない。
void testInvalidControllerConfigPreventsArm()
{
    const auto verify=[](const BalanceControlConfig& cfg) {
        ObservationFixture samples;
        StateEstimator estimator{estimatorFixture()};
        BalanceControl control{cfg};
        RobotSequence sequence{{2000000, true}};
        MotorCommand converter{motorFixture()};
        ControlCycle cycle{estimator,sequence,control,converter};
        ControlTickInput tick{};
        tick.firstElapsed=2000us;
        tick.interlocks=simulatedInterlocks().interlocks;
        tick.operations.arm=true;
        tick.observations=samples.observation(2000);
        auto result=cycle.step(tick);
        assert(result.estimate);
        assert(result.sequence.state==RobotState::Disarmed);
        assert(result.sequence.armSession==0);
        assert(result.sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!result.mathematicalTorques && !result.motorCommandPreview);
        // 後続の人工確認応答や再ARM要求も無効な固定設定を救済しない。
        tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
        tick.observations=samples.observation(4000);
        result=cycle.step(tick);
        assert(result.sequence.state==RobotState::Disarmed);
        assert(result.sequence.desiredMotorState==DesiredMotorState::StopAll);
        assert(!result.motorCommandPreview);
    };
    auto cfg=controlFixture();cfg.lqr.verified=false;verify(cfg);
    cfg=controlFixture();cfg.lqr.gain[0][0]=std::numeric_limits<float>::quiet_NaN();verify(cfg);
    cfg=controlFixture();cfg.lqr.max_position_error_m=0;verify(cfg);
    cfg=controlFixture();cfg.legPd.verified=false;verify(cfg);
    cfg=controlFixture();cfg.legPd.length_kp_n_m=-1;verify(cfg);
    cfg=controlFixture();cfg.yawPi.verified=false;verify(cfg);
    cfg=controlFixture();cfg.yawPi.integral_limit_nm=-1;verify(cfg);
    cfg=controlFixture();cfg.wheelTorqueLimitNm[1]=0;verify(cfg);
    cfg=controlFixture();cfg.positionReturnTimeS=0;verify(cfg);
    cfg=controlFixture();cfg.gasCylinder.installed=true;verify(cfg);
}

void testUnverifiedMotorConfigPreventsArm()
{
    ObservationFixture samples;
    auto conversion = motorFixture();
    conversion.c620[1].verified = false;
    MotorCommand converter{conversion};
    StateEstimator estimator{estimatorFixture()};
    BalanceControl balance{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    ControlCycle cycle{estimator, sequence, balance, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    const auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Disarmed);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.motorCommandPreview);
}


void testFirstTickNeedsMeasuredElapsedAndDisarmedPause()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(1000);

    // 初回の時間差が未供給なら2msとみなさず、ARMも受理しない。
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Disarmed);
    assert(result.estimateError == StateEstimateError::InvalidPeriod);
    assert(!result.motorCommandPreview);

    // 次の実測周期で初めて推定が成立し、明示ARMを受け付ける。
    tick.observations = samples.observation(3000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    assert(result.estimate && result.estimate->elapsed == 2000us);

    // 別のセッションではDISARMED中の長い保守待機を
    // 「稼働中6ms停止」と混同してFAULTにしない。
    StateEstimator secondEstimator{estimatorFixture()};
    BalanceControl secondControl{controlFixture()};
    RobotSequence secondSequence{{2000000, true}};
    MotorCommand secondConverter{motorFixture()};
    ControlCycle second{secondEstimator, secondSequence, secondControl, secondConverter};
    ObservationFixture secondSamples;
    tick.operations.arm = false;
    tick.observations = secondSamples.observation(10000);
    tick.firstElapsed = 2000us;
    assert(second.step(tick).sequence.state == RobotState::Disarmed);
    tick.observations = secondSamples.observation(110000);
    const auto paused = second.step(tick);
    assert(paused.sequence.state == RobotState::Disarmed);
    assert(paused.observedFaults == FaultFlags::None);
    assert(paused.estimate && paused.estimate->elapsed == 100000us);
}

void testKnownEmergencyStopDoesNotAppendUnrelatedArithmeticFault()
{
    ObservationFixture samples;
    auto invalid = motorFixture();
    invalid.c620[0].wheelTorqueNmPerAmp =
        std::numeric_limits<float>::denorm_min();
    MotorCommand converter{invalid};
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    tick.operations.arm = false;
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Balancing);

    // 故障が先に判明しているなら、変換オーバーフロー試験用の
    // 不適切な係数で数学トルクを計算せず、主因E-STOPだけを保持。
    tick.observations = samples.observation(6000);
    tick.observedFaults = FaultFlags::EmergencyStop;
    result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Fault);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.mathematicalTorques && !result.motorCommandPreview);
    assert(sequence.currentFault()->triggerFlags == FaultFlags::EmergencyStop);
}

void testWheelContinuityLossStopsSil()
{
    ObservationFixture samples;
    StateEstimator estimator{estimatorFixture()};
    BalanceControl control{controlFixture()};
    RobotSequence sequence{{2000000, true}};
    MotorCommand converter{motorFixture()};
    ControlCycle cycle{estimator, sequence, control, converter};
    ControlTickInput tick{};
    tick.firstElapsed = 2000us;
    tick.interlocks = simulatedInterlocks().interlocks;
    tick.operations.arm = true;
    tick.observations = samples.observation(2000);
    auto result = cycle.step(tick);
    assert(result.sequence.state == RobotState::Arming);
    tick.operations.arm = false;
    tick.armFeedback.session = result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations = samples.observation(4000);
    assert(cycle.step(tick).sequence.state == RobotState::Balancing);
    // 通信鮮度が有効でも巻数を喪失した位置は制御に使えない。
    samples.wheels[0].invalidateContinuity();
    tick.observations = samples.observation(6000);
    assert(tick.observations.motors.c620[0].fresh);
    result = cycle.step(tick);
    assert(result.estimateError == StateEstimateError::WheelFeedbackUnavailable);
    assert(result.sequence.state == RobotState::Fault);
    assert(result.sequence.desiredMotorState == DesiredMotorState::StopAll);
    assert(!result.mathematicalTorques && !result.motorCommandPreview);
    tick.observations = samples.observation(8000);
    assert(cycle.step(tick).sequence.state == RobotState::Fault);
    assert(!tick.observations.motors.c620[0].position);
}

void testStationaryPositionHoldWhenPushed()
{
    ObservationFixture pushedSamples;
    StateEstimator pushedEst{estimatorFixture()};
    auto cfg = controlFixture();
    cfg.lqr.gain[LqrWheelTotal][LqrPosition] = 2.0f;
    cfg.lqr.gain[LqrWheelTotal][LqrPitch] = 0.0f;
    cfg.lqr.gain[LqrHipTotal][LqrPitch] = 0.0f;
    BalanceControl pushedCtrl{cfg};
    RobotSequence pushedSeq{{2000000, true}};
    MotorCommand converter{motorFixture()};
    ControlCycle pushedCycle{pushedEst, pushedSeq, pushedCtrl, converter};
    ControlTickInput pTick{};
    pTick.firstElapsed = 2000us;
    pTick.interlocks = simulatedInterlocks().interlocks;
    pTick.operations.arm = true;
    pTick.observations = pushedSamples.observation(2000);
    auto pRes = pushedCycle.step(pTick);
    assert(pRes.sequence.state == RobotState::Arming);
    pTick.operations.arm = false;
    pTick.armFeedback.session = pRes.sequence.armSession;
    pTick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    pTick.observations = pushedSamples.observation(4000);
    assert(pushedCycle.step(pTick).sequence.state == RobotState::Balancing);
    pTick.movingTarget.emplace();
    pTick.movingTarget->speed_m_s = 0.0f;
    pTick.movingTarget->yaw_rate_rad_s = 0.0f;
    pTick.observations = pushedSamples.observation(6000);
    pRes = pushedCycle.step(pTick);
    assert(pRes.appliedReference && std::fabs(pRes.appliedReference->positionM) < 1e-6f);

    // 左右輪をそれぞれ正方向(left +800, right -800 counts)へ押し、外乱変位を2秒間維持する。
    // speed==0なら目標位置は0mのまま固定され、復元トルクが消滅しない(F446-NEW-1回帰テスト)。
    const std::uint16_t leftRaw = 1800;
    const std::uint16_t rightRaw = 200;
    for (int i = 0; i < 1000; ++i) {
        const std::uint64_t nowUs = 8000ull + static_cast<std::uint64_t>(i) * 2000ull;
        for (int sub = 1; sub <= 2; ++sub) {
            const std::uint64_t stamp = nowUs - 2000ull + static_cast<std::uint64_t>(sub) * 1000ull;
            pushedSamples.wheels[0].onFeedback(C620Feedback{1, leftRaw, 0, 0, 30}, stamp);
            pushedSamples.wheels[1].onFeedback(C620Feedback{2, rightRaw, 0, 0, 30}, stamp);
        }
        pTick.observations = {};
        pTick.observations.imu = {nowUs, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, true, true};
        pTick.observations.motors.sampledAtUs = nowUs;
        for (std::size_t j = 0; j < 4; ++j) {
            pTick.observations.motors.rs06[j].latest = Rs06FeedbackSample{
                Rs06StateReport{static_cast<std::uint8_t>(j + 1), 0xa6,
                                Rs06Report::Status, Rs06Mode::Running, 0,
                                -kPi / 2.0f, 0.0f, 0.0f, 30.0f},
                nowUs};
            pTick.observations.motors.rs06[j].fresh = true;
        }
        pTick.observations.motors.c620[0] = pushedSamples.wheels[0].feedback(nowUs);
        pTick.observations.motors.c620[1] = pushedSamples.wheels[1].feedback(nowUs);
        pRes = pushedCycle.step(pTick);
        assert(pRes.sequence.state == RobotState::Balancing);
        assert(pRes.appliedReference && pRes.mathematicalTorques);
        // 目標位置は初期位置0mのまま固定され、外乱位置へ追従しない。
        assert(std::fabs(pRes.appliedReference->positionM) < 1e-6f);
        assert(pRes.mathematicalTorques->wheelBalanceTotalNm < -0.01f);
    }
}

// 実機用途の数値経路を人工データだけで通す。実機設定やCAN所有者には接続しない。
void testPhysicalMathDomain(){
    auto cfg=estimatorFixture();
    for(auto& leg:cfg.legs){
        leg.model=LegGeometryModel::CadSixbarCandidate;
        leg.geometryVerified=true; // この試験の人工承認。製品設定に転記しない。
    }
    ObservationFixture samples;
    auto sample=[&](std::uint64_t us){
        auto in=samples.observation(us);
        const float d=std::acos(.3f/.44f);
        for(unsigned i=0;i<4;++i)
            in.motors.rs06[i].latest->report.angleRad=.1f+(i%2?-d:d);
        return in;
    };
    // 数学fixtureや片側未認定のCADを実機推定へ昇格させない。
    const auto first=sample(2000);
    StateEstimator wrong{estimatorFixture(),ControlDomain::Physical};
    assert(std::holds_alternative<StateEstimateError>(wrong.update(first,2000us)));
    auto partial=cfg;partial.legs[1].geometryVerified=false;
    StateEstimator unknown{partial,ControlDomain::Physical};
    assert(std::holds_alternative<StateEstimateError>(unknown.update(first,2000us)));
    StateEstimator math{cfg};
    const auto fixture=std::get<ControlSnapshot>(math.update(first,2000us));
    assert(fixture.fixtureOnly); // 幾何確認フラグだけで用途を変えない
    StateEstimator real{cfg,ControlDomain::Physical};
    auto snapshot=std::get<ControlSnapshot>(real.update(first,2000us));
    assert(!snapshot.fixtureOnly && std::fabs(snapshot.legs[0].mechanism.lengthM-.3f)<1e-6f);
    BalanceControl fixtureControl{controlFixture()};
    BalanceControl physicalControl{controlFixture(),ControlDomain::Physical};
    assert(!fixtureControl.initialize(snapshot));
    assert(!physicalControl.initialize(fixture));
    assert(physicalControl.initialize(snapshot));
    auto torque=physicalControl.compute(snapshot,{});
    assert(torque&&!torque->fixtureOnly);
    MotorCommand fixtureConverter{motorFixture()};
    MotorCommand physicalConverter{motorFixture(),ControlDomain::Physical};
    assert(fixtureConverter.evaluate(*torque).status==CommandStatus::InvalidInput);
    assert(fixtureControl.initialize(fixture));
    const auto fixtureTorque=fixtureControl.compute(fixture,{});
    assert(fixtureTorque&&fixtureTorque->fixtureOnly);
    assert(physicalConverter.evaluate(*fixtureTorque).status==CommandStatus::InvalidInput);
    const auto expected=fixtureConverter.evaluate(*fixtureTorque);
    const auto output=physicalConverter.evaluate(*torque);
    assert(!output.fixtureOnly&&output.status==expected.status);
    for(unsigned i=0;i<4;++i)
        assert(output.rs06[i].limitedMotorTorqueNm==expected.rs06[i].limitedMotorTorqueNm);
    for(unsigned i=0;i<2;++i)
        assert(output.c620[i].limitedCurrentA==expected.c620[i].limitedCurrentA);
    // 数値経路の成功と状態機械の許可は別。既存仕様はUnverifiedでARMINGを許すが、
    // 実機用途で転倒保護が未採用なら、他の条件が揃ってもARMを受理しない。
    {
        RobotSequence noLimitSequence{{50000,true}};
        ControlCycle noLimit{real,noLimitSequence,physicalControl,physicalConverter};
        ControlTickInput request{};request.firstElapsed=2000us;
        request.interlocks=simulatedInterlocks().interlocks;
        request.operations.arm=true;request.observations=first;
        const auto refused=noLimit.step(request);
        assert(refused.estimate&&refused.sequence.state==RobotState::Disarmed);
    }
    cfg.attitude.verified=true; // 以降は人工的に採用した構成
    StateEstimator limited{cfg,ControlDomain::Physical};
    // 全軸応答があってもSafeまでBALANCINGへ進めない。
    RobotSequence sequence{{50000,true}};
    ControlCycle cycle{limited,sequence,physicalControl,physicalConverter};
    ControlTickInput tick{};tick.firstElapsed=2000us;
    tick.interlocks=simulatedInterlocks().interlocks;
    tick.interlocks.mechanism=MechanismSafety::Unverified;
    tick.operations.arm=true;tick.observations=sample(4000);
    auto result=cycle.step(tick);
    assert(result.estimate&&!result.estimate->fixtureOnly);
    assert(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview);
    tick.operations.arm=false;tick.armFeedback.session=result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations=sample(6000);result=cycle.step(tick);
    assert(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview);
    // 上位Safeだけでは、未認定包絡を通過できない。
    tick.interlocks.mechanism=MechanismSafety::Safe;
    tick.observations=sample(8000);result=cycle.step(tick);
    assert(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview);

    // 別の人工構成で包絡が確認済みの場合を検査。物理安全の証明ではない。
    cfg.jointRanges=std::array<JointRange,4>{{{-2,2,true},{-2,2,true},{-2,2,true},{-2,2,true}}};
    cfg.mechanism={{.25f,.25f,.25f,.25f},{1,1,1,1},2000,true};
    StateEstimator bounded{cfg,ControlDomain::Physical};
    BalanceControl boundedControl{controlFixture(),ControlDomain::Physical};
    RobotSequence boundedSequence{{50000,true}};
    ControlCycle boundedCycle{bounded,boundedSequence,boundedControl,physicalConverter};
    tick.armFeedback={};tick.operations.arm=true;
    tick.interlocks.mechanism=MechanismSafety::Unverified;
    tick.observations=sample(10000);result=boundedCycle.step(tick);
    assert(result.sequence.state==RobotState::Arming&&!result.motorCommandPreview);
    tick.operations.arm=false;tick.armFeedback.session=result.sequence.armSession;
    tick.armFeedback.axes.fill(Rs06ArmStatus::Confirmed);
    tick.observations=sample(12000);result=boundedCycle.step(tick);
    assert(result.sequence.state==RobotState::Balancing&&!result.motorCommandPreview);
    tick.observations=sample(14000);result=boundedCycle.step(tick);
    assert(result.motorCommandPreview&&!result.motorCommandPreview->fixtureOnly);
    // 生成した実機用途の6軸値をそのままCAN符号化へ渡す。バスへの送信はしない。
    MotorFramePlan physicalPlan{{11,12,13,14},ControlDomain::Physical};
    const auto frames=physicalPlan.compose(result.sequence,*result.motorCommandPreview);
    assert(frames.status==MotorFramePreview::Status::Ready&&!frames.fixtureOnly&&frames.can1Count==4);
    for(unsigned i=0;i<4;++i) assert((frames.can1Type1[i].id&0xffu)==11u+i);
    assert(frames.can2Current.id==0x200u&&frames.can2Current.dlc==8);
    assert(frames.can2Current.data[0]||frames.can2Current.data[1]);
    for(unsigned i=4;i<8;++i) assert(frames.can2Current.data[i]==0);
    tick.interlocks.mechanism=MechanismSafety::Safe;
    tick.observations=sample(16000);
    // 推定は正常なまま、包絡成立速度を超過する。
    tick.observations.motors.rs06[0].latest->report.velocityRadPerSec=1.01f;
    result=boundedCycle.step(tick);
    assert(result.sequence.state==RobotState::Fault&&!result.motorCommandPreview);
    tick.observations=sample(18000);result=boundedCycle.step(tick);
    assert(result.sequence.state==RobotState::Fault&&!result.motorCommandPreview);
    // 異なる用途の変換器はARM前に拒否。
    StateEstimator another{cfg,ControlDomain::Physical};
    BalanceControl otherControl{controlFixture(),ControlDomain::Physical};
    RobotSequence otherSequence{{50000,true}};
    ControlCycle mismatch{another,otherSequence,otherControl,fixtureConverter};
    tick.interlocks=simulatedInterlocks().interlocks;
    tick.operations.arm=true;tick.observations=sample(20000);
    result=mismatch.step(tick);
    assert(result.estimate&&result.sequence.state==RobotState::Disarmed);
}

} // namespace

int main()
{
    testPhysicalMathDomain();
    testControllerMathAndReset();
    testStationaryPositionHoldWhenPushed();
    testGasCylinderCompensation();
    testGasCylinderFailureStopsCurrentCycle();
    testHostOnly500HzPipeline();
    testEstimatorFailurePreventsControl();
    testClearFaultNeedsCurrentRecoveryConditions();
    testJointRangeVetoDoesNotAuthorizeDrive();
    testAttitudeLimitStopsBalancingOnly();
    testEndToEnd500HzSilRunner();
    testSilSensorFaultAndClockRegression();
    testMotorConversionFailureTriggersSameCycleFault();
    testUnverifiedMotorConfigPreventsArm();
    testInvalidControllerConfigPreventsArm();
    testFirstTickNeedsMeasuredElapsedAndDisarmedPause();
    testKnownEmergencyStopDoesNotAppendUnrelatedArithmeticFault();
    testWheelContinuityLossStopsSil();
    std::puts("PASS: SIL 500 Hz estimator→sequence→math-only control, failure/stop");
}
