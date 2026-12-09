#include "balancing/app/F446RuntimeConfig.hpp"
#include "balancing/app/DriveExecution.hpp"
#include "balancing/communication/can/CanTxScheduler.hpp"

namespace balancing::drive_runtime {
namespace {
constexpr std::uint32_t kZeroOrigin=0xD001u; // 内部照合キー。CAN IDとは無関係。

DriveRuntimeExecution runtime;
}

DriveControlConfig configuration() noexcept { return productionRuntimeConfig.drive; }
void beginCycle() noexcept {}
bool handlesInvalidTiming() noexcept { return runtime.handlesInvalidTiming(); }

bool validateStopOutput(const MotorObservationConfig& config,bool selfDefinedCan2,
                        std::uint32_t diagnosticOrigin) noexcept
{
    if (!config.stopOutput.enabled) return true;
    if (!config.stopOutput.verified || !config.rs06MappingVerified ||
        !selfDefinedCan2 || !diagnosticOrigin || diagnosticOrigin==kZeroOrigin || runtime.bound()) return false;
    // ID1/2の車輪割当と他チャネル未使用はverifiedの対象。RS06は同一バス内で重複不可。
    return MotorService::validRs06Ids(config.rs06.motorIds);
}

ControlTickResult step(ControlCycle& cycle,RobotSequence& sequence,RemoteControlService& remote,
                       ApplicationObservation& observation,ControlTickInput input) noexcept
{
    return runtime.step(cycle,sequence,remote,observation,input).control;
}
void finishCycle(RobotSequence& sequence,RemoteControlService& remote,
                 ApplicationObservation& observation,std::uint64_t nowUs) noexcept
{
    runtime.finishCycle(sequence,remote,observation,nowUs);
}
void bind(ControlCycle&,RobotSequence& sequence,MotorService& motors,MotorCanLink& link,
          CanTxScheduler& can1,CanTxScheduler& can2,StopOutputConfig config) noexcept
{
    if (config.enabled && config.verified && motors.hasRs06Configuration() && !runtime.bound()) {
        (void)runtime.bind(sequence,motors,link,can1,can2);
    }
}
void poll() noexcept
{
    runtime.poll();
}
void onTxTerminal(CanBus bus,TxToken token,CanTxOutcome outcome,std::uint64_t atUs) noexcept
{
    runtime.onTxTerminal(bus,token,outcome,atUs);
}
}
