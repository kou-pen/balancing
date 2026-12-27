#include "balancing_f446_bench_bridge.h"
#include "balancing/bench/MotorBench.hpp"
#include "balancing/bench/SixAxisBench.hpp"
#include "balancing/device/F446Watchdog.hpp"
#include "balancing/communication/can/ProtocolId.hpp"

#ifdef BALANCING_BENCH_BUILD
namespace balancing {
namespace {
constexpr auto notifications=CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_RX_FIFO0_MSG_PENDING |
    CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_BUSOFF | CAN_IT_ERROR;
// 実機IDや上限を推測で設定しない。検証済み設定への変更は別承認。
// 既定は無効。物理操作元からの入力も既定は接続しない。
enum class BenchProfile { Single, SixAxis };
struct BoardConfig {
    BenchProfile profile{BenchProfile::Single};
    MotorBenchConfig single{};
    SixAxisBenchConfig six{};
};
// 既定では単軸も6軸も未認定。明示採用時だけ起動選択する。
constexpr BoardConfig boardConfig{};

bool filters(CAN_HandleTypeDef& handle,const MotorBenchConfig& cfg,bool stopOnly=false)
{
    const bool rs=cfg.axis==BenchAxis::Rs06 && !stopOnly;
    const unsigned first=rs?0u:14u;
    // 共有フィルタRAMの所属を維持し、選択バスの旧バンクも無効化する。
    for (unsigned i=0;i<14;++i) {
        CAN_FilterTypeDef f{};
        f.FilterBank=first+i;
        f.SlaveStartFilterBank=14;
        f.FilterMode=CAN_FILTERMODE_IDMASK;
        f.FilterScale=CAN_FILTERSCALE_32BIT;
        f.FilterFIFOAssignment=CAN_FILTER_FIFO0;
        const bool enabled=i<(rs||stopOnly?2u:3u);
        f.FilterActivation=enabled?ENABLE:DISABLE;
        if (enabled) {
            // RS06の状態/故障ビットだけはマスク。軸/主機IDとIDE/RTRは厳密。
            std::uint32_t word=rs?
                (((i==0?2u:24u)<<24u | (std::uint32_t{cfg.motorId}<<8u) | cfg.hostId)<<3u)|CAN_RI0R_IDE:
                (0x200u+cfg.motorId)<<21u;
            std::uint32_t mask=rs?
                ((0x1f00ffffu<<3u)|CAN_RI0R_IDE|CAN_RI0R_RTR):
                ((0x7ffu<<21u)|CAN_RI0R_IDE|CAN_RI0R_RTR);
            // C620単軸では既に使用するCAN2上の既存非常停止だけを追加受信する。
            // DLCはRouterで確認する。通常運転のARM/速度要求は許可しない。
            if(stopOnly || (!rs && i>0)){
                using namespace protocol;
                const auto id=encodeId({0,DataType::Common,i==(stopOnly?0u:1u)?NodeId::F303:NodeId::Pi,NodeId::Broadcast,1});
                if(!id) return false;
                word=(*id<<3u)|CAN_RI0R_IDE;
                mask=(0x1fffffffu<<3u)|CAN_RI0R_IDE|CAN_RI0R_RTR;
            }
            f.FilterIdHigh=word>>16u;f.FilterIdLow=word&0xffffu;
            f.FilterMaskIdHigh=mask>>16u;f.FilterMaskIdLow=mask&0xffffu;
        }
        if (HAL_CAN_ConfigFilter(&handle,&f)!=HAL_OK) return false;
    }
    return true;
}
// C620単軸・CAN1専用構成では第2のCanPortを構築しない。
std::optional<CanPort> makeStopPort(CAN_HandleTypeDef& handle,bool enabled) noexcept {
    if(enabled) return std::optional<CanPort>{std::in_place,handle};
    return std::nullopt;
}
struct Runtime {
    Runtime(CAN_HandleTypeDef& handle,CAN_HandleTypeDef& can2,const MotorBenchConfig& cfg) noexcept:
        bus{cfg.axis==BenchAxis::Rs06?1u:2u},
        clock{SystemCoreClock/1000000u},port{handle},stopPort{makeStopPort(can2,cfg.rs06Can2StopReceiver)},
        bench{port,cfg,stopPort?&*stopPort:nullptr} {}
    unsigned bus;
    CanClock clock;
    CanPort port;
    std::optional<CanPort> stopPort;
    MotorBench bench;
    std::optional<std::uint32_t> sequence{};
    std::optional<std::uint64_t> lastUs{};
    CycleHealthMonitor health{};
    WatchdogPort watchdog{};
};
std::optional<Runtime> runtime;
bool started=false,rollbackFailed=false;
struct SixRuntime {
    SixRuntime(CAN_HandleTypeDef& a,CAN_HandleTypeDef& b,const SixAxisBenchConfig& cfg) noexcept:
        clock{SystemCoreClock/1000000u},port1{a},port2{b},bench{port1,port2,cfg} {}
    CanClock clock;
    CanPort port1,port2;
    SixAxisBench bench;
    std::optional<std::uint32_t> sequence{};
    std::optional<std::uint64_t> lastUs{};
    CycleHealthMonitor health{};
    WatchdogPort watchdog{};
};
std::optional<SixRuntime> sixRuntime;
bool sixStarted=false;
// 共有フィルタRAMを各バス14バンクずつ設定する。停止IDも正確に受ける。
bool sixFilters(CAN_HandleTypeDef& handle,bool rs,const SixAxisBenchConfig& cfg) noexcept {
    using namespace protocol;
    for(unsigned i=0;i<14;++i){
        CAN_FilterTypeDef f{};
        f.FilterBank=(rs?0u:14u)+i;f.SlaveStartFilterBank=14;
        f.FilterMode=CAN_FILTERMODE_IDMASK;f.FilterScale=CAN_FILTERSCALE_32BIT;
        f.FilterFIFOAssignment=CAN_FILTER_FIFO0;
        std::uint32_t word{},mask{};
        if(rs && i<8){
            const auto motor=cfg.rs06.motorIds[i/2];
            word=(((i%2?24u:2u)<<24u)|(std::uint32_t{motor}<<8u)|cfg.rs06.hostId)<<3u;
            word|=CAN_RI0R_IDE;
            mask=(0x1f00ffffu<<3u)|CAN_RI0R_IDE|CAN_RI0R_RTR;
        }else if(!rs && i<2){
            word=(0x201u+i)<<21u;mask=(0x7ffu<<21u)|CAN_RI0R_IDE|CAN_RI0R_RTR;
        }else if(!rs && i<4){
            const auto id=encodeId({0,DataType::Common,i==2?NodeId::F303:NodeId::Pi,NodeId::Broadcast,1});
            if(!id) return false;
            word=(*id<<3u)|CAN_RI0R_IDE;
            mask=(0x1fffffffu<<3u)|CAN_RI0R_IDE|CAN_RI0R_RTR;
        }
        f.FilterActivation=mask?ENABLE:DISABLE;
        f.FilterIdHigh=word>>16u;f.FilterIdLow=word&0xffffu;
        f.FilterMaskIdHigh=mask>>16u;f.FilterMaskIdLow=mask&0xffffu;
        if(HAL_CAN_ConfigFilter(&handle,&f)!=HAL_OK) return false;
    }
    return true;
}
BF446_BenchResult wireResult(BenchOperationResult r) noexcept {
    switch(r){
    case BenchOperationResult::None:return BF446_BENCH_NO_OPERATION;
    case BenchOperationResult::Started:return BF446_BENCH_STARTED;
    case BenchOperationResult::StopRequested:return BF446_BENCH_STOP_REQUESTED;
    default:return BF446_BENCH_REJECTED;
    }
}
}
bool startCanBench(CAN_HandleTypeDef* can1,CAN_HandleTypeDef* can2,
                   const MotorBenchConfig& cfg) noexcept
{
    // 一度の起動に固定。通常起動との混用はビルド構成で排除する。
    if (runtime || started || sixRuntime || sixStarted || rollbackFailed || !MotorBench::validConfig(cfg) ||
        !can1 || !can2 || can1->Instance!=CAN1 || can2->Instance!=CAN2 ||
        HAL_CAN_GetState(can1)!=HAL_CAN_STATE_READY ||
        HAL_CAN_GetState(can2)!=HAL_CAN_STATE_READY || !CanClock::enable()) return false;
    auto& selected=*(cfg.axis==BenchAxis::Rs06?can1:can2);
    auto* const stopHandle=cfg.rs06Can2StopReceiver?can2:nullptr;
    // 停止受信を明示したRS06構成では両バスのフィルタを起動前に確定する。
    if (!filters(selected,cfg) || (stopHandle && !filters(*stopHandle,cfg,true))) return false;
    auto rollback=[&]{
        // 片側失敗でも公開済みポートを破棄し、起動した全バスを停止する。
        const auto previous=__get_PRIMASK();
        __disable_irq();
        __HAL_CAN_DISABLE_IT(&selected,notifications);
        if(stopHandle) __HAL_CAN_DISABLE_IT(stopHandle,notifications);
        runtime.reset();
        __set_PRIMASK(previous);
        for(auto* h:{stopHandle,&selected})
            if(h && HAL_CAN_GetState(h)!=HAL_CAN_STATE_READY && HAL_CAN_Stop(h)!=HAL_OK)
                rollbackFailed=true;
    };
    if (HAL_CAN_Start(&selected)!=HAL_OK ||
        (stopHandle && HAL_CAN_Start(stopHandle)!=HAL_OK)) { rollback();return false; }
    const auto mask=__get_PRIMASK();
    __disable_irq();
    runtime.emplace(selected,*can2,cfg);
    __set_PRIMASK(mask);
    // CAN2は受信・異常通知だけ。送信要求の所有者やスケジューラを設けない。
    const auto receiveNotifications=notifications & ~CAN_IT_TX_MAILBOX_EMPTY;
    if (HAL_CAN_ActivateNotification(&selected,notifications)!=HAL_OK ||
        (stopHandle && HAL_CAN_ActivateNotification(stopHandle,receiveNotifications)!=HAL_OK)) {
        rollback();
        return false;
    }
    started=true;
    return true;
}
bool startCanSixAxisBench(CAN_HandleTypeDef* a,CAN_HandleTypeDef* b,const SixAxisBenchConfig& cfg) noexcept {
    if(runtime || started || sixRuntime || sixStarted || rollbackFailed ||
       !SixAxisBench::validConfig(cfg) || !a || !b || a->Instance!=CAN1 || b->Instance!=CAN2 ||
       HAL_CAN_GetState(a)!=HAL_CAN_STATE_READY || HAL_CAN_GetState(b)!=HAL_CAN_STATE_READY ||
       !CanClock::enable()) return false;
    if(!sixFilters(*a,true,cfg)||!sixFilters(*b,false,cfg)) return false;
    auto rollback=[&]{
        const auto old=__get_PRIMASK();__disable_irq();
        __HAL_CAN_DISABLE_IT(a,notifications);__HAL_CAN_DISABLE_IT(b,notifications);
        sixRuntime.reset();
        __set_PRIMASK(old);
        for(auto* h:{b,a}) if(HAL_CAN_GetState(h)!=HAL_CAN_STATE_READY && HAL_CAN_Stop(h)!=HAL_OK)
            rollbackFailed=true;
    };
    if(HAL_CAN_Start(a)!=HAL_OK || HAL_CAN_Start(b)!=HAL_OK){rollback();return false;}
    const auto old=__get_PRIMASK();__disable_irq();
    sixRuntime.emplace(*a,*b,cfg);
    __set_PRIMASK(old);
    if(HAL_CAN_ActivateNotification(a,notifications)!=HAL_OK ||
       HAL_CAN_ActivateNotification(b,notifications)!=HAL_OK){rollback();return false;}
    sixStarted=true;
    return true;
}
bool bindBenchWatchdog(WatchdogConfig config) noexcept
{
    if(sixStarted){
        if(sixRuntime->sequence || sixRuntime->watchdog.summary().configured ||
           !config.verified || !config.refresh) return false;
        sixRuntime->watchdog=WatchdogPort{config};
        return true;
    }
    // 起動済みの選択バスにのみ結合する。周期開始後は上書きできない。
    if (!started || runtime->sequence || runtime->watchdog.summary().configured ||
        !config.verified || !config.refresh) return false;
    runtime->watchdog=WatchdogPort{config};
    return true;
}
std::optional<MotorBenchSummary> canBenchSummary() noexcept
{
    if (!started) return std::nullopt;
    return runtime->bench.summary(runtime->clock.sample());
}
// 固定構成の選択だけを行う。失敗時に別モードへフォールバックしない。
bool startConfiguredBench(CAN_HandleTypeDef* a,CAN_HandleTypeDef* b,const BoardConfig& cfg) noexcept {
    return cfg.profile==BenchProfile::SixAxis?startCanSixAxisBench(a,b,cfg.six):
                                             startCanBench(a,b,cfg.single);
}
std::optional<SixAxisBenchSummary> canSixAxisBenchSummary() noexcept {
    if(!sixStarted) return std::nullopt;
    return sixRuntime->bench.summary(sixRuntime->clock.sample());
}
BenchOperationResult serviceCanSixAxisBench(std::uint32_t sequence,bool permit,SixAxisBenchOperation op) noexcept {
    if(!sixStarted) return (op.start||op.stop)?BenchOperationResult::Rejected:BenchOperationResult::None;
    auto& r=*sixRuntime;
    const auto now=r.clock.sample();
    bool continuous=r.sequence.has_value();
    if(r.sequence){
        const auto delta=static_cast<std::uint32_t>(sequence-*r.sequence);
        const bool badClock=r.lastUs && (now<=*r.lastUs || now-*r.lastUs>=6000u);
        if(!delta || delta>=3u || badClock) r.bench.fault();
        continuous=delta==1u && !badClock;
    }
    const CycleTicket ticket{sequence,now};
    const bool begun=r.health.begin(ticket);
    r.sequence=sequence;r.lastUs=now;
    const auto hw=f446WatchdogSummary();
    const auto wd=r.watchdog.summary();
    // IWDG実起動・健全な過去完了・デバッグ停止なしを要求。許可は保存しない。
    const bool safe=permit && hw.state==BF446_WATCHDOG_STARTED && !hw.debugFrozen &&
        !hw.refreshFailed && wd.configured && wd.successes>0 && !wd.failures;
    const bool rejected=op.start && !op.stop && !(safe && begun && continuous);
    if(!(safe && begun && continuous)) op.start=false;
    const auto result=r.bench.poll(now,safe&&begun,op);
    if(begun){
        const auto end=r.clock.sample();
        const bool within=end>=now && end-now<6000u;
        if(!within) r.bench.fault();
        if(const auto proof=r.health.complete(ticket,end,within)){
            if(wd.configured && !r.watchdog.refresh(*proof)) r.bench.fault();
        }
    }
    // pollが開始を受理しても、同一周期の処理時間・IWDG異常でFAULTに
    // なり得る。最終状態が有効化中でなければ開始成功を返さない。
    // 停止要求の応答と既存の駆動禁止・停止処理は変更しない。
    const bool startFailed=result==BenchOperationResult::Started &&
        r.bench.state()!=BenchState::Enabling;
    return (rejected||startFailed)?BenchOperationResult::Rejected:result;
}
}
extern "C" bool balancing_f446_bench_start(CAN_HandleTypeDef* c1,CAN_HandleTypeDef* c2)
{ return balancing::startConfiguredBench(c1,c2,balancing::boardConfig); }

extern "C" bool balancing_f446_bench_capture_irq(std::uint8_t bus)
{
    using namespace balancing;
    if(sixRuntime && (bus==1u||bus==2u)){
        auto& port=bus==1u?sixRuntime->port1:sixRuntime->port2;
        port.captureInterrupt(sixRuntime->clock.sample());
        return true;
    }
    if (!runtime) return false;
    if(bus==2u && runtime->stopPort){
        runtime->stopPort->captureInterrupt(runtime->clock.sample());
        return true;
    }
    if(runtime->bus!=bus) return false;
    runtime->port.captureInterrupt(runtime->clock.sample());
    return true;
}
balancing::BenchOperationResult balancing::serviceCanBench(std::uint32_t sequence,bool permit,BenchOperation operation) noexcept
{
    if (!started) return (operation.start || operation.stop)?BenchOperationResult::Rejected:BenchOperationResult::None;
    auto& r=*runtime;
    const auto now=r.clock.sample();
    // 周期番号とDWT進行を別に確認する。停止処理は故障後も継続する。
    bool operationAllowed=r.sequence.has_value();
    if (r.sequence) {
        const auto delta=static_cast<std::uint32_t>(sequence-*r.sequence);
        // 既存6ms契約: 1回取りこぼしても6ms未満の処理は許容する。
        // 重複、逆順（unsignedで大差）、3周期以上、時計停止を故障とする。
        const bool badClock=r.lastUs && (now<=*r.lastUs || now-*r.lastUs>=6000u);
        if (delta==0u || delta>=3u || badClock) r.bench.fault();
        // 欠落1回は従来通り停止/送信処理を継続できるが、新規操作は
        // 連続した番号の周期に限る。取りこぼした操作を再生しない。
        operationAllowed=delta==1u && !badClock;
    }
    const CycleTicket ticket{sequence,now};
    const bool begun=r.health.begin(ticket);
    r.sequence=sequence;r.lastUs=now;
    // 6軸と同じ独立許可・実IWDG条件。入力は現在周期に限り、保存しない。
    const auto hw=f446WatchdogSummary();
    const auto wd=r.watchdog.summary();
    const bool safe=permit && hw.state==BF446_WATCHDOG_STARTED && !hw.debugFrozen &&
        !hw.refreshFailed && wd.configured && wd.successes>0 && !wd.failures;
    const bool canStart=safe && begun && operationAllowed;
    const bool rejectedStart=operation.start && !operation.stop && !canStart;
    if(!canStart) operation.start=false;
    // 許可を失った有効化/駆動中の軸はCAN回収・新規送信の前にFAULTへ。
    const auto before=r.bench.summary(now).state;
    if(!(safe && begun) && (before==BenchState::Enabling || before==BenchState::Pulsing))
        r.bench.fault();
    const auto result=r.bench.poll(now,operation);
    // 6軸側と同じ周期完了時間条件。停止中の更新処理は継続する。
    if(begun){
        const auto end=r.clock.sample();
        const bool within=end>=now && end-now<6000u;
        if(!within) r.bench.fault();
        if(const auto proof=r.health.complete(ticket,end,within)){
            if(wd.configured && !r.watchdog.refresh(*proof)) r.bench.fault();
        }
    }
    // 同一周期の異常で開始が無効になった場合は成功を返さない。
    // RS06はEnabling、C620は直接Pulsingへ移るので両方を許す。
    const auto state=r.bench.summary(now).state;
    const bool startFailed=result==BenchOperationResult::Started &&
        state!=BenchState::Enabling && state!=BenchState::Pulsing;
    return (rejectedStart||startFailed)?BenchOperationResult::Rejected:result;
}

// 実機の入力割当は未確定。生成mainは既定で操作なしを渡す。
extern "C" BF446_BenchResult balancing_f446_bench_service(std::uint32_t sequence,bool permit,bool start,bool stop,float output)
{
    using namespace balancing;
    if(sixStarted){
        // 旧単軸ABIから6軸開始を生成しない。mainの無操作周期と停止だけを配送。
        const auto result=balancing_f446_six_axis_bench_service(sequence,false,false,stop,nullptr);
        return start&&!stop?BF446_BENCH_REJECTED:result;
    }
    return wireResult(serviceCanBench(sequence,permit,{start,stop,output}));
}
extern "C" BF446_BenchResult balancing_f446_six_axis_bench_service(std::uint32_t sequence,
    bool permit,bool start,bool stop,const float output[6]){
    using namespace balancing;
    SixAxisBenchOperation op{start&&output,stop,{}};
    if(op.start&&!op.stop) for(unsigned i=0;i<6;++i) op.output[i]=output[i];
    const auto result=serviceCanSixAxisBench(sequence,permit,op);
    return start&&!stop&&!output?BF446_BENCH_REJECTED:wireResult(result);
}
#endif
