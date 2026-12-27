#include "balancing/bench/SixAxisBench.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace balancing {
namespace {
constexpr std::uint64_t controlGapUs=6000u;
constexpr std::uint32_t origin=0xB100u;
}
bool SixAxisBench::validConfig(const SixAxisBenchConfig& c) noexcept {
    // 旧単軸ベンチの上限を拡大しない。同時試験の安全は別途確認する。
    return c.verified && MotorService::validRs06Ids(c.rs06.motorIds) &&
        c.pulseDurationMs>0 && c.pulseDurationMs<=200 &&
        c.enableTimeoutUs>0 && c.enableTimeoutUs<=150000u &&
        c.rs06TxTimeoutUs>4000u && c.wheelTxTimeoutUs>2000u &&
        std::all_of(c.limits.begin(),c.limits.end(),[](float v){
            return std::isfinite(v)&&v>0&&v<=.5f;
        });
}
SixAxisBench::SixAxisBench(CanPort& a,CanPort& b,SixAxisBenchConfig c) noexcept
    :can1_{a},can2_{b},config_{c},motors_{c.rs06},tx1_{a},tx2_{b},
     link_{motors_,tx1_},tx_{tx1_,tx2_,origin},router_{*this,&tx1_,&tx2_}
{
    if (&a!=&b && validConfig(c)) state_=BenchState::Stopping;
}
bool SixAxisBench::active() const noexcept {
    return state_==BenchState::Enabling || state_==BenchState::Pulsing;
}
bool SixAxisBench::fresh(std::uint64_t now) const noexcept {
    const auto fb=motors_.feedback(now);
    for(const auto& a:fb.rs06)
        if(!a.fresh || !a.latest || a.latest->report.faultBits) return false;
    for(const auto& a:fb.c620)
        if(!a.fresh || !a.latest) return false;
    return true;
}
bool SixAxisBench::stopped(std::uint64_t now) const noexcept {
    for(const auto& a:motors_.rs06Status(now))
        if(!a.disableConfirmed || !a.feedbackFresh || a.stopPending || a.motorFault || a.stopTxFailed)
            return false;
    return tx_.stopDeliveryReady(stopAt_,now,config_.wheelTxTimeoutUs);
}
bool SixAxisBench::validOutput(const std::array<float,6>& v) const noexcept {
    bool any=false;
    for(unsigned i=0;i<6;++i){
        if(!std::isfinite(v[i]) || std::fabs(v[i])>config_.limits[i]) return false;
        any|=v[i]!=0;
    }
    return any;
}
void SixAxisBench::stop(bool failed) noexcept {
    if(state_==BenchState::Disabled) return;
    if(active()){
        tx_.withdraw(); // 未受付を破棄し、受付済みの旧指令は終端まで管理する。
        stopAt_=lastPoll_.value_or(0);
    }
    output_={};
    if(failed || state_==BenchState::Fault) state_=BenchState::Fault;
    else if(active()) state_=BenchState::Stopping;
}
void SixAxisBench::fault() noexcept { stop(true); }
SixAxisBenchSummary SixAxisBench::summary(std::uint64_t now) const noexcept {
    return {state_,motors_.feedback(now),motors_.rs06Status(now),
            !active()&&stopped(now),tx_.summary()};
}
BenchOperationResult SixAxisBench::poll(std::uint64_t now,bool permit,SixAxisBenchOperation op) noexcept {
    auto result=(op.start||op.stop)?BenchOperationResult::Rejected:BenchOperationResult::None;
    if(state_==BenchState::Disabled) return result;
    const bool timingBad=lastPoll_ && (now<=*lastPoll_ || now-*lastPoll_>=controlGapUs);
    if(timingBad){ stop(true); if(now<*lastPoll_) now=*lastPoll_; }
    lastPoll_=now;
    can1_.pollBus(now);can2_.pollBus(now);
    pollCanEvents(&can1_,&can2_,router_);
    // MotorBenchと同じ。採取後に届いた報告で鮮度なしと誤判定しない。
    if(latestRxUs_>now && latestRxUs_-now<controlGapUs){now=latestRxUs_;lastPoll_=now;}
    const auto motorFaults=motors_.takeObservedFaults(now);
    const bool txFault=tx_.takeFault();
    if(motorFaults!=FaultFlags::None || txFault) stop(true);
    if(active() && (!permit || !fresh(now))) stop(true);
    if(state_==BenchState::Enabling){
        const auto ack=motors_.rs06ArmFeedback(now);
        if(now-requestedAt_>=config_.enableTimeoutUs ||
            std::any_of(ack.axes.begin(),ack.axes.end(),[](auto a){return a==Rs06ArmStatus::Failed;}))
            stop(true);
        else if(ack.session==session_ && !ack.stopPending &&
            tx_.stopDeliveryReady(stopAt_,now,config_.wheelTxTimeoutUs) &&
            std::all_of(ack.axes.begin(),ack.axes.end(),[](auto a){return a==Rs06ArmStatus::Confirmed;})){
            state_=BenchState::Pulsing;pulseAt_=now;lastRsDue_.reset();
            tx_.beginActive(now,config_.rs06TxTimeoutUs,config_.wheelTxTimeoutUs);
            tx_.markDriving();
        }
    }
    if(state_==BenchState::Pulsing){
        const auto ack=motors_.rs06ArmFeedback(now);
        if(tx_.deadlineFault(now) || ack.session!=session_ || ack.stopPending ||
           !std::all_of(ack.axes.begin(),ack.axes.end(),[](auto a){return a==Rs06ArmStatus::Confirmed;}))
            stop(true);
        else if(now-pulseAt_>=std::uint64_t{config_.pulseDurationMs}*1000u) stop(false);
    }
    // 停止送達を現在の観測と照合してから、新しいゼロを予約する。
    if(state_==BenchState::Stopping && fresh(now) && stopped(now)) state_=BenchState::Idle;
    if(state_==BenchState::Idle && (!fresh(now)||!stopped(now))) state_=BenchState::Stopping;
    if(op.stop){stop(false);result=BenchOperationResult::StopRequested;}
    else if(op.start && !timingBad && permit && state_==BenchState::Idle &&
            validOutput(op.output) && session_<std::numeric_limits<ArmSessionId>::max()){
        output_=op.output;requestedAt_=now;++session_;state_=BenchState::Enabling;
        result=BenchOperationResult::Started;
    }

    // 4軸Type1と2軸共通0x200を全て符号化してから予約する。
    if(state_==BenchState::Pulsing){
        std::array<CanFrame,4> rs{};
        bool ok=true;
        for(unsigned i=0;i<4;++i){
            const auto f=Rs06Codec::encodeTorque(config_.rs06.motorIds[i],output_[i]);
            if(!f) ok=false; else rs[i]=*f;
        }
        const auto wheel=C620Codec::encodeCurrent({output_[4],output_[5],0,0},.5f);
        if(!ok||!wheel) stop(true);
        else {
            if(!lastRsDue_||now-*lastRsDue_>=4000u){
                lastRsDue_=now;
                if(!tx_.queue(CanBus::Can1,rs,4,now)) stop(true);
            }
            if(active() && !tx_.queue(CanBus::Can2,{*wheel},1,now)) stop(true);
        }
    }
    // 生成異常も含め、停止は非ゼロ符号化の結果に依存させない。
    if(state_!=BenchState::Pulsing && !tx_.queueZero(now)) stop(true);
    const auto desired=state_==BenchState::Enabling?DesiredMotorState::EnableRs06:
        state_==BenchState::Pulsing?DesiredMotorState::DriveAllowed:DesiredMotorState::StopAll;
    const auto phase=state_==BenchState::Enabling?RobotState::Arming:
        state_==BenchState::Pulsing?RobotState::Balancing:
        state_==BenchState::Fault?RobotState::Fault:RobotState::Disarmed;
    motors_.applySequence({phase,desired,session_},now);
    link_.submitPending(now);
    for(unsigned i=0;i<4;++i) tx_.service(CanBus::Can1,link_,now);
    tx_.service(CanBus::Can2,link_,now);
    return result;
}
void SixAxisBench::onCanReceive(CanBus bus,CanRxTarget target,const CanFrame& f,std::uint64_t at) noexcept {
    if(at>latestRxUs_) latestRxUs_=at;
    if(target==CanRxTarget::EmergencyStop){stop(true);return;}
    // 通常の機器リンクと同じ復号・軸割当。既知軸の壊れた報告は停止へ。
    if(bus==CanBus::Can2 && !f.extended && (f.id==0x201u||f.id==0x202u) &&
       !C620Codec::decodeFeedback(f)) stop(true);
    if(bus==CanBus::Can1 && f.extended && (f.id>>24u==2u||f.id>>24u==24u)){
        const auto id=(f.id>>8u)&0xffu;
        if(std::find(config_.rs06.motorIds.begin(),config_.rs06.motorIds.end(),id)!=config_.rs06.motorIds.end() &&
           (f.id&0xffu)==config_.rs06.hostId && !Rs06Codec::decodeFeedback(f)) stop(true);
    }
    link_.onCanReceive(bus,target,f,at);
}
void SixAxisBench::onCanTransmit(CanBus bus,TxToken token,CanTxOutcome outcome,std::uint64_t at) noexcept {
    link_.onCanTransmit(bus,token,outcome,at);
    tx_.onTxTerminal(bus,token,outcome,at);
}
void SixAxisBench::onCanPortStatus(CanBus bus,CanEventKind kind,std::uint64_t at) noexcept {
    link_.onCanPortStatus(bus,kind,at);
    if(kind!=CanEventKind::BusRecovered) stop(true);
}
}
