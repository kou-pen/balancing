#include "balancing/app/DriveExecution.hpp"
#include <algorithm>

namespace balancing {
namespace {
constexpr std::uint32_t driveOrigin=0xD000u,zeroOrigin=0xD001u;
constexpr std::uint64_t rsPeriod=4000;
}

DriveExecution::DriveExecution(RobotSequence& sequence,MotorService& motors,
    MotorCanLink& link,CanTxScheduler& can1,CanTxScheduler& can2,
    DriveExecutionConfig config,Compose compose) noexcept
    :sequence_{sequence},motors_{motors},link_{link},tx_{can1,can2,compose?driveOrigin:zeroOrigin},
     config_{config},compose_{compose}
{
    // 生成境界が存在しても軸割当と独立した期限が成立しなければARMを許可しない。
    // 通常実機起動には生成関数そのものを渡さない。
    configured_=compose_ && motors_.hasRs06Configuration() &&
        config_.rs06TxTimeoutUs && config_.c620TxTimeoutUs;
}
void DriveExecution::fault(FaultFlags flags) noexcept
{
    pending_=pending_|flags;
    outputFaults_=outputFaults_|flags;
}
FaultFlags DriveExecution::txFaults(std::uint64_t nowUs) const noexcept
{
    return tx_.deadlineFault(nowUs)?FaultFlags::ExternalFault:FaultFlags::None;
}
void DriveExecution::withdraw() noexcept
{
    tx_.withdraw();
    activeSince_.reset();
    lastRsDue_.reset();
    active_=false;
}
bool DriveExecution::queue(CanBus bus,const MotorFramePreview& preview,std::uint64_t nowUs) noexcept
{
    if (bus==CanBus::Can1) return tx_.queue(bus,preview.can1Type1,preview.can1Count,nowUs);
    if (preview.status==MotorFramePreview::Status::ZeroCurrentOnly) return tx_.queueZero(nowUs);
    return tx_.queue(bus,{preview.can2Current},1,nowUs);
}
bool DriveExecution::acceptStopCycle(const ApplicationObservation& obs,std::uint64_t now) noexcept
{
    // 停止専用は新規回収のみ。欠落した周期を後追いせず現在のゼロを送る。
    const auto& health=obs.cycleHealth;
    if (!health.inProgress || !health.lastStarted || !obs.motors) return false;
    const auto ticket=*health.lastStarted;
    const bool fresh=(!lastGeneration_ || obs.motors->generation>*lastGeneration_) &&
        now>=ticket.startedAtUs && (!lastClock_ || now>=*lastClock_);
    const auto delta=lastTicket_?
        static_cast<std::uint32_t>(ticket.eventSequence-lastTicket_->eventSequence):1u;
    const bool forward=delta!=0u && delta<0x80000000u &&
        (!lastTicket_ || ticket.startedAtUs>lastTicket_->startedAtUs);
    if (!fresh || !forward) return false;
    lastTicket_=ticket;
    lastGeneration_=obs.motors->generation;
    cycleSeen_=true;
    return true;
}

void DriveExecution::step(ControlCycle& control,const ApplicationObservation& obs,
                          ControlTickInput& input,DriveExecutionResult& result) noexcept
{
    result={};
    const auto now=input.observations.motors.sampledAtUs;
    input.interlocks.driveLimitsVerified &= configured_;
    input.observedFaults=input.observedFaults|pending_;
    pending_=FaultFlags::None;
    input.armFeedback=motors_.rs06ArmFeedback(now);
    if (compose_) {
        input.observedFaults=input.observedFaults|txFaults(now)|motors_.takeObservedFaults(now);
        if (lastTick_ && now<=*lastTick_)
            input.observedFaults=input.observedFaults|FaultFlags::ControlTiming;
        if (!lastTick_ || now>*lastTick_) lastTick_=now;
    }

    if (input.operations.clearFault && sequence_.state()==RobotState::Fault) {
        const auto record=sequence_.currentFault();
        const auto axes=motors_.rs06Status(now);
        // FAULT解除は非駆動への遷移であり、停止指令の受付だけを根拠にしない。
        // 4軸のTx後の新規Reset報告と、車輪の新規ゼロ送達・旧送信終端が必要。
        // 停止専用構成では車輪ゼロ周期3回分(6ms)を送達鮮度に使う。
        // 駆動用のゲイン・期限設定が未検証でも停止確認は可能。
        const auto zeroAge=compose_?config_.c620TxTimeoutUs:6000u;
        input.operations.clearFaultAuthorized &= motors_.hasRs06Configuration() && record &&
            input.observedFaults==FaultFlags::None && !input.armFeedback.stopPending &&
            std::all_of(axes.begin(),axes.end(),[](const auto& a) {
                return a.disableConfirmed && a.feedbackFresh && !a.stopPending &&
                       !a.motorFault && !a.stopTxFailed;
            }) && tx_.stopDeliveryReady(record->occurredAtUs,now,zeroAge);
    }

    // 両モードとも推定とRobotSequenceは同一のControlCycleを一度だけ実行。
    // 停止専用ではその前に新規ゼロ予約を確定し、従来の観測境界を保持する。
    if (!compose_ && acceptStopCycle(obs,now) && !tx_.queueZero(now))
        fault(FaultFlags::ExternalFault);
    control.step(input,result.control);
    auto decision=result.control.sequence;
    if (!compose_) {
        // 生成境界がない場合、アダプタが現在の時計でpollを呼びStopAllのみ適用。
        // 未成立周期で新しいゼロを作らず、以前の停止要求だけを進める。
        return;
    }

    const bool allowed=configured_ && decision.desiredMotorState==DesiredMotorState::DriveAllowed;
    // BALANCING遷移周期は数値指令がまだないため車輪ゼロ。
    const bool hasCommand=allowed && result.control.motorCommandPreview.has_value();
    if (allowed && !activeSince_) {
        activeSince_=now;
        tx_.beginActive(now,config_.rs06TxTimeoutUs,config_.c620TxTimeoutUs);
    }
    if (!allowed && activeSince_) withdraw();
    if (hasCommand) {
        result.frames=compose_(decision,*result.control.motorCommandPreview);
        const auto& plan=*result.frames;
        if (plan.status==MotorFramePreview::Status::Ready && plan.fixtureOnly) {
            tx_.markDriving();
            const bool rsDue=!lastRsDue_ || now-*lastRsDue_>=rsPeriod;
            bool ok=true;
            if (rsDue) {
                // 過去の4ms周期は後追いせず、今の世代だけを登録。
                if (!lastRsDue_) {
                    lastRsDue_=now;
                } else {
                    const auto diff=now-*lastRsDue_;
                    lastRsDue_=diff<2u*rsPeriod
                        ? *lastRsDue_+rsPeriod
                        : *lastRsDue_+(diff/rsPeriod)*rsPeriod;
                }
                ok=queue(CanBus::Can1,plan,now);
            }
            if (ok) ok=queue(CanBus::Can2,plan,now);
            if (ok) { active_=true;result.outputInhibited=false; }
        }
        if (result.outputInhibited) {
            // 一部の予約だけ成立しても旧指令を残さない。状態遷移は次周期へ委ねる。
            fault(FaultFlags::ExternalFault);
            withdraw();
            decision.desiredMotorState=DesiredMotorState::StopAll;
            result.frames.reset();
        }
    }
    if (!configured_) decision.desiredMotorState=DesiredMotorState::StopAll;
    if (result.outputInhibited) {
        // 停止は駆動用生成関数の成否に依存させない。
        // queueZeroは既存の固定0x200ゼロと送信終端管理を所有する。
        result.frames.reset();
        if (tx_.queueZero(now)) {
            auto& zero=result.frames.emplace();
            zero.status=MotorFramePreview::Status::ZeroCurrentOnly;
            zero.can2Current={0x200u,{},8u,false};
        } else {
            fault(FaultFlags::ExternalFault);
        }
    }
    motors_.applySequence(decision,now);
    link_.submitPending(now);
    poll(now);
}

void DriveExecution::service(CanBus bus,std::uint64_t nowUs) noexcept
{
    // 通常停止のCAN2は1回、SILは最大4回。どちらも同じ受付・終端管理。
    const unsigned limit=(!compose_ && bus==CanBus::Can2)?1u:4u;
    for (unsigned i=0;i<limit;++i) {
        const auto progress=tx_.service(bus,link_,nowUs);
        if (tx_.takeFault()) fault(FaultFlags::ExternalFault);
        if (progress.result!=ScheduledTxResult::Accepted &&
            (!compose_ || (progress.result!=ScheduledTxResult::Expired &&
                          progress.result!=ScheduledTxResult::Invalid))) break;
    }
}
void DriveExecution::poll(std::uint64_t nowUs) noexcept
{
    if (!compose_) {
        if (!cycleSeen_ || (lastClock_ && nowUs<*lastClock_)) return;
        lastClock_=nowUs;
        motors_.applySequence({sequence_.state(),DesiredMotorState::StopAll,0},nowUs);
        link_.submitPending(nowUs);
    } else {
        fault(txFaults(nowUs));
        if (active_ && pending_!=FaultFlags::None) {
            withdraw();
            const RobotSequenceResult stopped{sequence_.state(),DesiredMotorState::StopAll,0};
            motors_.applySequence(stopped,nowUs);
            // 停止ゼロは生成関数を経由せず既存の共通ゼロ入口を用いる。
            (void)tx_.queueZero(nowUs);
            link_.submitPending(nowUs);
        }
    }
    service(CanBus::Can1,nowUs);
    service(CanBus::Can2,nowUs);
}
void DriveExecution::onTxTerminal(CanBus bus,TxToken token,CanTxOutcome outcome,
                                   std::uint64_t atUs) noexcept
{
    tx_.onTxTerminal(bus,token,outcome,atUs);
    if (tx_.takeFault() && (!compose_ || active_)) fault(FaultFlags::ExternalFault);
}
StopOutputSummary DriveExecution::stopSummary() const noexcept
{
    const auto& w=tx_.summary()[4];
    StopOutputSummary summary{};
    summary.enabled=!compose_;
    summary.zeroQueued=w.queued;summary.zeroAccepted=w.accepted;
    summary.zeroSent=w.sent;summary.zeroDropped=w.dropped;summary.zeroFailed=w.failed;
    summary.lastZeroSentUs=w.lastSentUs;summary.outputFaults=outputFaults_;
    if (lastClock_) summary.rs06=motors_.rs06Status(*lastClock_);
    return summary;
}

bool DriveRuntimeExecution::bind(RobotSequence& sequence,MotorService& motors,MotorCanLink& link,
    CanTxScheduler& can1,CanTxScheduler& can2,DriveExecutionConfig config,
    DriveExecution::Compose compose) noexcept
{
    // 通常・試験のいずれも同じ所有者。起動後に別のCANや生成関数を差し替えない。
    if (execution_) return false;
    execution_.emplace(sequence,motors,link,can1,can2,config,compose);
    return true;
}
void DriveRuntimeExecution::step(ControlCycle& cycle,RobotSequence& sequence,
    RemoteControlService& remote,ApplicationObservation& observation,ControlTickInput& input,
    DriveExecutionResult& evaluated) noexcept
{
    evaluated={};
    const auto now=input.observations.motors.sampledAtUs;
    if (!execution_) {
        // CAN所有者への結合前は送信も停止送達証明もできない。
        // 校正済みの数学設定や上位のready入力だけでARMを開始させない。
        // 観測・状態更新は継続し、既存の非駆動ゲートだけを強制する。
        input.interlocks.driveLimitsVerified=false;
        input.operations.clearFaultAuthorized=false;
        cycle.step(input,evaluated.control);
        observation.operatorTarget=remote.update(sequence.state(),now);
        return;
    }
    if (execution_->hasDrivePath()) {
        // 運動目標は現在の観測時刻・状態を用いる。安全条件を新たにtrueにしない。
        observation.operatorTarget=remote.update(sequence.state(),now);
        input.movingTarget=observation.operatorTarget.value_or(OperatorTarget{});
        execution_->step(cycle,observation,input,evaluated);
        // 状態遷移後の非駆動目標を同じ時刻で確定。変化率は二重に進めない。
        if (sequence.state()!=RobotState::Balancing)
            observation.operatorTarget=remote.update(sequence.state(),now);
        return;
    }
    // 停止専用の新規周期/時計境界を維持し、停止要求の送達だけを進める。
    execution_->step(cycle,observation,input,evaluated);
    poll();
    observation.stopOutput=execution_->stopSummary();
    observation.operatorTarget=remote.update(sequence.state(),now);
}
void DriveRuntimeExecution::poll() noexcept
{
    if (execution_) if (const auto now=observationClockUs()) execution_->poll(*now);
}
void DriveRuntimeExecution::onTxTerminal(CanBus bus,TxToken token,CanTxOutcome outcome,
    std::uint64_t atUs) noexcept
{
    if (execution_) execution_->onTxTerminal(bus,token,outcome,atUs);
}
}
