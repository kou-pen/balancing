#include "DriveSil.hpp"

namespace balancing {
namespace {
// 試験バイナリだけが人工設定と実際の模擬CAN送信所有者を保持する。
// 初期化前の構築失敗では設定を破棄し、次の呼出しに持ち越さない。
std::optional<DriveSilProfile> profile;
DriveRuntimeExecution runtime;
std::optional<DriveSilResult> result;
std::optional<MotorFramePlan> framePlan;
MotorFramePreview composeFixture(const RobotSequenceResult& seq,const MotorCommandPreview& command) noexcept
{
    static unsigned driveFrames=0;
    if (profile->failCompositionAfterDriveFrames && driveFrames>=profile->failCompositionAfterDriveFrames)
        return {MotorFramePreview::Status::EncodingFailed};
    if (seq.desiredMotorState==DesiredMotorState::DriveAllowed) ++driveFrames;
    return framePlan->compose(seq,command);
}
}
bool initializeDriveSil(const DriveSilProfile& p) noexcept
{
    if (applicationObservation() || observationClockUs() ||
        p.communication.communication.allowMockPowerRequests ||
        p.communication.communication.tokenOrigin==0xD000u ||
        (p.communication.faultCapacity && !p.communication.faultSlots)) return false;
    profile=p;
    if (!initializeApplicationRuntime(p.communication)) {
        profile.reset();
        return false;
    }
    return true;
}
std::optional<DriveSilResult> driveSilObservation() noexcept { return result; }

namespace drive_runtime {
DriveControlConfig configuration() noexcept
{
    if (!profile) return {};
    if (profile->physicalProfile) return profile->physicalProfile->drive;
    return {profile->estimator,profile->arm,profile->controller,profile->converter};
}
void beginCycle() noexcept { result.reset(); }
bool handlesInvalidTiming() noexcept { return runtime.handlesInvalidTiming(); }
bool physicalDriveBound() noexcept { return runtime.physicalDriveBound(); }

void step(ControlCycle& cycle,RobotSequence& sequence,RemoteControlService& remote,
          ApplicationObservation& observation,ControlTickInput& input,ControlTickResult& out) noexcept
{
    // SIL設定が存在しても模擬CAN所有者と結合するまでは非駆動。
    if (!runtime.bound()) {
        DriveExecutionResult evaluated{};
        runtime.step(cycle,sequence,remote,observation,input,evaluated);
        out=evaluated.control;
        return;
    }
    input.interlocks=profile->interlocks;
    input.interlocks.powerReady &= observation.power.ready;
    input.interlocks.motorsReady &= observation.motors->rs06MappingVerified;
    const auto& cfg=profile->controller;
    // 一括readyでは未検証の個別ゲインを許可しない。
    input.interlocks.modelVerified &= cfg.lqr.verified && cfg.legPd.verified && cfg.yawPi.verified;
    runtime.step(cycle,sequence,remote,observation,input,result.emplace());
    out=result->control;
}
bool validateStopOutput(const MotorObservationConfig& c,bool can2,std::uint32_t origin) noexcept {
    if (profile && profile->physicalProfile)
        return c.stopOutput.enabled && c.stopOutput.verified && can2 && origin!=0xD000u && origin!=0xD001u;
    return !c.stopOutput.enabled;
}
void bind(ControlCycle&,RobotSequence& sequence,MotorService& motors,MotorCanLink& link,
          CanTxScheduler& tx1,CanTxScheduler& tx2,StopOutputConfig stop) noexcept
{
    if (profile && !runtime.bound()) {
        if (profile->physicalProfile) {
            if (!runtime.bindPhysical(sequence,motors,link,tx1,tx2,*profile->physicalProfile,stop))
                (void)runtime.bind(sequence,motors,link,tx1,tx2);
            return;
        }
        framePlan.emplace(motors.rs06BusConfig().motorIds);
        (void)runtime.bind(sequence,motors,link,tx1,tx2,profile->tx,composeFixture);
    }
}
void poll() noexcept
{
    runtime.poll();
}
void onTxTerminal(CanBus b,TxToken t,CanTxOutcome outcome,std::uint64_t atUs) noexcept
{
    runtime.onTxTerminal(b,t,outcome,atUs);
}
}
}
