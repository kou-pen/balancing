#include "balancing/device/F446Watchdog.hpp"
#include "balancing/bench/MotorBench.hpp"
#include "balancing/bench/SixAxisBench.hpp"
#include "balancing/communication/can/ProtocolId.hpp"
#include "balancing_f446_bench_bridge.h"
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cstring>
#include <cstdio>
#include <limits>

using namespace balancing;
namespace {
CAN_TypeDef can1{},can2{};
TestDwtRegisters dwt{};
TestCoreDebugRegisters debug{};
std::uint32_t primask{};
std::array<CAN_FilterTypeDef,28> filters{};
std::array<unsigned,2> notifications{};
unsigned filterCalls{},startCalls{},stopCalls{};
int failFilter=-1;
bool failStart{},failNotification{},failRollback{},sixMode{},rsStopMode{};
int failStartBus=-1,failNotificationBus=-1;
unsigned index(CAN_HandleTypeDef* h) { return h->Instance==&can1?0u:1u; }
CAN_TypeDef& regs(unsigned bus) { return bus==1?can1:can2; }
constexpr MotorBenchConfig rsCfg{BenchAxis::Rs06,11,0xfd,0.2f,8,10000,true};
constexpr MotorBenchConfig wheelCfg{BenchAxis::C620,4,0,0.2f,8,10000,true};

void rx(unsigned bus,std::uint32_t id,bool extended,unsigned dlc=8) {
    auto& r=regs(bus);
    assert(r.RF0R.count<3);
    r.sFIFOMailBox[r.RF0R.count++]={extended?(id<<3u)|CAN_RI0R_IDE:id<<21u,dlc,0,0};
}
void rs(unsigned motor=11,unsigned host=0xfd,unsigned mode=0) {
    rx(1,(2u<<24u)|(mode<<22u)|(motor<<8u)|host,true);
}
void advance(unsigned us) { dwt.CYCCNT+=us*168u; }
unsigned pending(unsigned bus) {
    unsigned n=0;
    for (auto& box:regs(bus).sTxMailBox) if (box.TIR&CAN_TI0R_TXRQ) ++n;
    return n;
}
void expectStop(unsigned bus) {
    assert(pending(bus)==1 && !pending(3-bus));
    for (auto& box:regs(bus).sTxMailBox) if (box.TIR&CAN_TI0R_TXRQ) {
        assert(box.TDTR==8 && box.TDLR==0 && box.TDHR==0);
        if (bus==1) assert((box.TIR>>3u)==0x0400fd0bu && (box.TIR&CAN_TI0R_IDE));
        else assert((box.TIR>>21u)==0x200u && !(box.TIR&CAN_TI0R_IDE));
    }
}
// 生成mainと同じC ABIへ人工操作を渡す。物理入力は接続しない。
bool operationAccepted{};
BF446_BenchResult service(std::uint32_t seq,bool start=false,bool stop=false,float output=0.0f,bool permit=true) {
    const auto result=balancing_f446_bench_service(seq,permit,start,stop,output);
    // Simulate the mailbox ownership bit which hardware changes on TXRQ.
    for (unsigned bus:{1u,2u}) for (unsigned i=0;i<3;++i)
        if (regs(bus).sTxMailBox[i].TIR&CAN_TI0R_TXRQ)
            regs(bus).TSR.bits&=~(CAN_TSR_TME0<<i);
    return result;
}
void finish(unsigned bus,bool sent=true) {
    auto& r=regs(bus);
    for (unsigned i=0;i<3;++i) if (r.sTxMailBox[i].TIR&CAN_TI0R_TXRQ) {
        r.sTxMailBox[i].TIR&=~CAN_TI0R_TXRQ;
        r.TSR.bits|=(CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|(sent?CAN_TSR_TXOK0:CAN_TSR_TERR0))<<(8*i));
    }
    assert(balancing_f446_bench_capture_irq(bus));
}
BF446_BenchResult operation(std::uint32_t seq,bool start,bool stop=false,float output=0.1f) {
    const auto result=service(seq,start,stop,output);
    operationAccepted=result==BF446_BENCH_STARTED;
    return result;
}
void expectDrive(unsigned bus,unsigned type=1) {
    assert(pending(bus)==1 && !pending(3-bus));
    for(const auto& box:regs(bus).sTxMailBox) if(box.TIR&CAN_TI0R_TXRQ) {
        assert(box.TDTR==8);
        if(bus==1) {
            assert((box.TIR&CAN_RI0R_IDE) && (box.TIR>>27u)==type);
            assert(((box.TIR>>3u)&0xffu)==11);
        } else {
            assert(!(box.TIR&CAN_RI0R_IDE) && (box.TIR>>21u)==0x200u);
            // 選択したC620 ID4だけが非ゼロ。他3チャネルは全ゼロ。
            assert(box.TDLR==0 && (box.TDHR&0xffffu)==0 && (box.TDHR>>16u)!=0);
        }
    }
}
void freshReport(unsigned bus,unsigned mode=0) {
    if(bus==1) rs(11,0xfd,mode); else rx(2,0x204,false);
    assert(balancing_f446_bench_capture_irq(bus));
}
void startTestWatchdog() {
    balancing_f446_watchdog_capture_reset_flags();
    assert(startF446Watchdog({true,true,32,499})==BF446_WATCHDOG_STARTED);
}
void testOperation(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,unsigned bus,bool faultMode) {
    assert(startCanBench(&h1,&h2,bus==1?rsCfg:wheelCfg));
    startTestWatchdog();
    unsigned seq=1;
    operation(seq,true);assert(!operationAccepted);expectStop(bus);
    advance(2000);operation(++seq,true);assert(!operationAccepted);expectStop(bus);
    // 旧停止の送達後の新規報告を回収してから同周期の操作を処理。
    advance(100);finish(bus);advance(100);freshReport(bus);
    advance(1800);operation(++seq,true,false,std::numeric_limits<float>::quiet_NaN());
    assert(!operationAccepted && canBenchSummary()->state==BenchState::Idle);
    if(bus==2)expectStop(bus);
    // 停止と開始の同時操作は停止だけ。
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);operation(++seq,true,true);
    assert(!operationAccepted && canBenchSummary()->state==BenchState::Idle);
    if(bus==2)expectStop(bus);
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);operation(++seq,true,false,0.3f);
    assert(!operationAccepted && canBenchSummary()->state==BenchState::Idle);
    if(bus==2)expectStop(bus);
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);operation(++seq,true);
    assert(operationAccepted);
    if(bus==1) {
        expectDrive(1,3);
        // 送達前のRunning報告では駆動開始しない。
        advance(100);freshReport(1,2);advance(1900);service(++seq);
        expectDrive(1,3);assert(canBenchSummary()->state==BenchState::Enabling);
        advance(100);finish(1);advance(100);freshReport(1,2);
        advance(1800);service(++seq);expectDrive(1);
    } else expectDrive(2);
    assert(canBenchSummary()->state==BenchState::Pulsing);
    // 旧非ゼロ受付中に明示中止。または周期異常による停止。
    advance(2000);
    if(faultMode) {
        assert(operation(seq,true)==BF446_BENCH_REJECTED); // 重複番号
        assert(canBenchSummary()->state==BenchState::Fault);
    } else {
        // 一周期欠落でも開始は拒否し、同時の停止は処理する。
        seq+=2;
        assert(operation(seq,true,true)==BF446_BENCH_STOP_REQUESTED);
        assert(!operationAccepted && canBenchSummary()->state==BenchState::Stopping);
    }
    assert(regs(bus).TSR.aborts!=0);expectDrive(bus);
    advance(100);finish(bus,false);advance(1900);service(++seq);expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);service(++seq);
    if(faultMode) {
        assert(canBenchSummary()->state==BenchState::Fault);
        if(pending(bus))expectStop(bus);
        advance(2000);assert(operation(++seq,true)==BF446_BENCH_REJECTED);
        assert(!operationAccepted);
        if(pending(bus))expectStop(bus);
        return;
    }
    assert(canBenchSummary()->state==BenchState::Idle);
    // 自動再始動なし、次の明示開始でのみパルスを実行。
    if(pending(bus)){expectStop(bus);advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);service(++seq);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus)){expectStop(bus);advance(100);finish(bus);advance(1900);}else advance(2000);
    // 1周期欠落では既存のFAULT閾値を変えないが操作を通さない。
    freshReport(bus);seq+=2;
    assert(operation(seq,true)==BF446_BENCH_REJECTED && canBenchSummary()->state==BenchState::Idle);
    if(pending(bus)){expectStop(bus);advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);operation(++seq,true);
    assert(operationAccepted);
    if(bus==1) {
        expectDrive(1,3);advance(100);finish(1);advance(100);freshReport(1,2);
        advance(1800);service(++seq);expectDrive(1);
    } else expectDrive(2);
    // 8msの既存fixture時間を満了して停止。各周期の受信と終端を回収。
    for(unsigned i=1;i<=4;++i) {
        if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
        freshReport(bus,bus==1?2:0);service(++seq);
        if(i==4)expectStop(bus);
        else if(pending(bus))expectDrive(bus);
    }
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);service(++seq);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus))expectStop(bus);
    // 未配送の異常がある周期では新規操作を通さない。
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    regs(bus).RF0R.flags=CAN_RF0R_FOVR0;regs(bus).ESR=CAN_ESR_BOFF;
    assert(balancing_f446_bench_capture_irq(bus));
    assert(operation(++seq,true)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Fault);
    assert(!pending(3-bus));
}
void testSinglePermit(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,const char* mode) {
    const bool rs=!std::strcmp(mode,"--single-permit-rs") ||
                  !std::strcmp(mode,"--single-permit-rs-enable");
    const unsigned bus=rs?1u:2u;
    const bool noWatchdog=!std::strcmp(mode,"--single-permit-no-iwdg");
    const bool frozen=!std::strcmp(mode,"--single-permit-frozen");
    assert(startCanBench(&h1,&h2,rs?rsCfg:wheelCfg));
    if(frozen) DBGMCU->APB1FZ=DBGMCU_APB1_FZ_DBG_IWDG_STOP;
    if(!noWatchdog) startTestWatchdog();
    assert(service(1,true,false,.1f,true)==BF446_BENCH_REJECTED);expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
    assert(service(2,true,false,.1f,false)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);
    const auto result=service(3,true,false,.1f,true);
    if(noWatchdog||frozen){
        assert(result==BF446_BENCH_REJECTED);
        assert(canBenchSummary()->state==BenchState::Idle);
        expectStop(bus);return;
    }
    assert(result==BF446_BENCH_STARTED);
    expectDrive(bus,rs?3:1);
    unsigned seq=3;
    if(rs && std::strcmp(mode,"--single-permit-rs-enable")){
        advance(100);finish(bus);advance(100);freshReport(bus,2);advance(1800);
        service(++seq);expectDrive(bus);
        assert(canBenchSummary()->state==BenchState::Pulsing);
    }
    advance(2000);
    // 許可は保持されない。開始との競合でも旧有効化/駆動を撤回。
    const bool simultaneousStop=!std::strcmp(mode,"--single-permit-rs-enable");
    assert(service(++seq,true,simultaneousStop,.1f,false)==
           (simultaneousStop?BF446_BENCH_STOP_REQUESTED:BF446_BENCH_REJECTED));
    assert(canBenchSummary()->state==BenchState::Fault && regs(bus).TSR.aborts);
    advance(100);finish(bus,false);advance(100);freshReport(bus,rs?2:0);advance(1800);
    assert(service(++seq,true,false,.1f,true)==BF446_BENCH_REJECTED);
    expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
    assert(service(++seq,true,true,.1f,false)==BF446_BENCH_STOP_REQUESTED);
    assert(canBenchSummary()->state==BenchState::Fault);
    if(pending(bus))expectStop(bus);
    assert(!pending(3-bus));
}
void testSingleWatchdog(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,unsigned bus,bool activeFailure) {
    // 認定フラグは人工HAL内だけ。既存IWDGの更新失敗を注入する。
    balancing_f446_watchdog_capture_reset_flags();
    assert(startCanBench(&h1,&h2,bus==1?rsCfg:wheelCfg));
    assert(startF446Watchdog({true,true,32,499})==BF446_WATCHDOG_STARTED);
    assert(service(1)==BF446_BENCH_NO_OPERATION);
    expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
    service(2);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);
    unsigned seq=3;
    if(activeFailure) {
        assert(operation(seq,true)==BF446_BENCH_STARTED);
        assert(canBenchSummary()->state==BenchState::Pulsing);
        expectDrive(bus);
        advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
        ++seq;
    }
    iwdgRefreshResult=HAL_ERROR;
    // 既存fixtureはservice終了後にTMEを更新する。同周期の取消検査では
    // IWDG更新の時点でTXRQ受付済みを模擬し、物理bxCANの占有に揃える。
    iwdgRefreshHook=[]{
        for(unsigned bus:{1u,2u}) for(unsigned i=0;i<3;++i)
            if(regs(bus).sTxMailBox[i].TIR&CAN_TI0R_TXRQ)
                regs(bus).TSR.bits&=~(CAN_TSR_TME0<<i);
    };
    const auto result=operation(seq,!activeFailure);
    iwdgRefreshHook=nullptr;
    assert(f446WatchdogSummary().refreshFailed);
    // 同周期で失敗した開始を成功として返さない。既存非ゼロは取消要求。
    assert(canBenchSummary()->state==BenchState::Fault);
    assert(result==(activeFailure?BF446_BENCH_NO_OPERATION:BF446_BENCH_REJECTED));
    assert(regs(bus).TSR.aborts!=0);
    iwdgRefreshResult=HAL_OK;
    advance(100);finish(bus,false);advance(100);freshReport(bus);advance(1800);
    assert(operation(++seq,true)==BF446_BENCH_REJECTED);
    expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
    assert(operation(++seq,true)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Fault);
    if(pending(bus))expectStop(bus);
    assert(iwdgRefreshCalls==seq-2); // 失敗後は実HAL更新を再試行しない
}
bool accepts(unsigned bank,std::uint32_t word) {
    const auto& f=filters[bank];
    const auto id=(f.FilterIdHigh<<16u)|f.FilterIdLow;
    const auto mask=(f.FilterMaskIdHigh<<16u)|f.FilterMaskIdLow;
    return f.FilterActivation==ENABLE && ((word^id)&mask)==0;
}
// 未承認候補が実際のCAN2フィルタに入らず、フィルタを人工的に迂回しても
// 現行ランタイムで開始にならないことを検査する。物理CANは一切使わない。
void injectCandidateFrames(){
    for(auto id:{0x0880c410u,0x0880c411u,0x08804c12u}){
        for(unsigned bank=14;bank<28;++bank)
            assert(!accepts(bank,(id<<3u)|4u));
        rx(2,id,true);
        auto& box=regs(2).sFIFOMailBox[regs(2).RF0R.count-1];
        // 生のlittle-endian bxCANワードで、形式上妥当な未承認フレームを注入。
        box.RDLR=id==0x0880c410u?0x003e3412u:id==0x0880c411u?0xff813412u:0x11003412u;
        box.RDHR=id==0x0880c410u?0u:id==0x0880c411u?0x7f400100u:0x00000300u;
        assert(balancing_f446_bench_capture_irq(2));
    }
}
void testCandidateSingle(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,bool rs){
    auto cfg=rs?rsCfg:wheelCfg;
    cfg.rs06Can2StopReceiver=rs;
    rsStopMode=rs;
    assert(startCanBench(&h1,&h2,cfg));
    startTestWatchdog();
    const unsigned bus=rs?1u:2u;
    service(1);expectStop(bus);
    advance(100);finish(bus);advance(100);freshReport(bus);advance(1800);
    service(2);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus)){advance(100);finish(bus);advance(1900);}else advance(2000);
    freshReport(bus);
    injectCandidateFrames();
    assert(service(3)==BF446_BENCH_NO_OPERATION);
    assert(canBenchSummary()->state==BenchState::Idle);
    if(pending(bus))expectStop(bus);
    assert(!pending(3-bus));
}
void testWheelEstop(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,bool fromPi) {
    using namespace balancing::protocol;
    const auto id=encodeId({0,DataType::Common,fromPi?NodeId::Pi:NodeId::F303,NodeId::Broadcast,1});
    assert(id);
    assert(startCanBench(&h1,&h2,wheelCfg));
    startTestWatchdog();
    service(1);expectStop(2);
    advance(100);finish(2);advance(100);freshReport(2);advance(1800);
    service(2);expectStop(2);
    assert(canBenchSummary()->state==BenchState::Idle);
    // 正しいIDでもDLCが不正なら非常停止として配送しない。
    advance(100);finish(2);advance(100);freshReport(2);
    rx(2,*id,true,1);assert(balancing_f446_bench_capture_irq(2));
    advance(1800);assert(operation(3,true)==BF446_BENCH_STARTED);
    expectDrive(2);
    // 駆動中の正規DLC0非常停止と新しい開始要求が同時でもFAULTが優先。
    advance(2000);rx(2,*id,true,0);assert(balancing_f446_bench_capture_irq(2));
    assert(operation(4,true)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Fault);
    assert(regs(2).TSR.aborts!=0);
    advance(100);finish(2,false);advance(100);freshReport(2);advance(1800);
    assert(operation(5,true)==BF446_BENCH_REJECTED);expectStop(2);
    advance(100);finish(2);advance(100);freshReport(2);advance(1800);
    assert(operation(6,true)==BF446_BENCH_REJECTED);expectStop(2);
    assert(canBenchSummary()->state==BenchState::Fault);
    // 既存2送信元の固定拡張IDだけを追加許可し、通常操作やRTRを通さない。
    for(unsigned i=0;i<2;++i){
        const auto stop=encodeId({0,DataType::Common,i?NodeId::Pi:NodeId::F303,NodeId::Broadcast,1});
        assert(stop && accepts(15+i,(*stop<<3u)|4u));
        assert(!accepts(15+i,(*stop<<3u)|6u) && !accepts(15+i,(*stop<<3u)));
        assert(!accepts(15+i,((*stop^1u)<<3u)|4u));
        assert(!accepts(15+i,(0x0880c402u<<3u)|4u));
    }
    assert(startCalls==1 && !pending(1) && !notifications[0]);
}
void testRsStop(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,const char* mode) {
    using namespace balancing::protocol;
    auto cfg=rsCfg;cfg.rs06Can2StopReceiver=true;
    auto invalid=wheelCfg;invalid.rs06Can2StopReceiver=true;
    assert(!startCanBench(&h1,&h2,invalid));
    rsStopMode=true;
    if(!std::strcmp(mode,"--rs-estop-rollback")){
        failFilter=14;assert(!startCanBench(&h1,&h2,cfg)&&startCalls==0);
        failFilter=-1;failStartBus=1;
        assert(!startCanBench(&h1,&h2,cfg)&&stopCalls==2);
        assert(!canBenchSummary()&&!balancing_f446_bench_capture_irq(1)&&!balancing_f446_bench_capture_irq(2));
        failStartBus=-1;failNotificationBus=1;
        assert(!startCanBench(&h1,&h2,cfg)&&stopCalls==4);
        assert(!notifications[0]&&!notifications[1]&&!canBenchSummary());
        assert(!balancing_f446_bench_capture_irq(1)&&!balancing_f446_bench_capture_irq(2));
        failNotificationBus=-1;
        assert(startCanBench(&h1,&h2,cfg));
        service(1);expectStop(1);
        return;
    }
    assert(startCanBench(&h1,&h2,cfg));
    startTestWatchdog();
    assert(startCalls==2 && filterCalls==28 && notifications[0] && notifications[1]);
    assert(!(notifications[1]&CAN_IT_TX_MAILBOX_EMPTY));
    for(unsigned i=0;i<28;++i)
        assert(filters[i].FilterActivation==((i<2||(i>=14&&i<16))?ENABLE:DISABLE));
    for(unsigned i=0;i<2;++i){
        const auto id=encodeId({0,DataType::Common,i?NodeId::Pi:NodeId::F303,NodeId::Broadcast,1});
        assert(id&&accepts(14+i,(*id<<3u)|4u)&&!accepts(14+i,(*id<<3u)|6u));
        assert(!accepts(14+i,*id<<3u)&&!accepts(14+i,((*id^1u)<<3u)|4u));
        assert(!accepts(14+i,(0x0880c402u<<3u)|4u)&&!accepts(14+i,0x201u<<21u));
    }
    const auto id=encodeId({0,DataType::Common,
        !std::strcmp(mode,"--rs-estop-pi")?NodeId::Pi:NodeId::F303,NodeId::Broadcast,1});
    assert(id);
    service(1);expectStop(1);
    advance(100);finish(1);advance(100);freshReport(1);advance(1800);
    service(2);assert(canBenchSummary()->state==BenchState::Idle);
    advance(2000);
    rx(2,*id,true,1);assert(balancing_f446_bench_capture_irq(2));
    assert(operation(3,true)==BF446_BENCH_STARTED);expectDrive(1,3);
    advance(100);finish(1);advance(100);freshReport(1,2);advance(1800);
    service(4);assert(canBenchSummary()->state==BenchState::Pulsing);expectDrive(1);
    advance(2000);
    if(!std::strcmp(mode,"--rs-estop-busoff")) regs(2).ESR=CAN_ESR_BOFF;
    else if(!std::strcmp(mode,"--rs-estop-rxlost")) regs(2).RF0R.flags=CAN_RF0R_FOVR0;
    else rx(2,*id,true,0);
    assert(balancing_f446_bench_capture_irq(2));
    assert(operation(5,true)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Fault && regs(1).TSR.aborts);
    assert(!pending(2));
    regs(2).ESR=0;assert(balancing_f446_bench_capture_irq(2));
    advance(100);finish(1,false);advance(100);freshReport(1,2);advance(1800);
    assert(operation(6,true)==BF446_BENCH_REJECTED);expectStop(1);
    advance(100);finish(1);advance(100);freshReport(1);advance(1800);
    assert(operation(7,true)==BF446_BENCH_REJECTED);
    assert(canBenchSummary()->state==BenchState::Fault && !pending(2));
}
void testFilters(unsigned bus) {
    const auto first=bus==1?0u:14u;
    assert(filterCalls==14);
    for (unsigned i=first;i<first+14;++i) {
        assert(filters[i].SlaveStartFilterBank==14 && filters[i].FilterFIFOAssignment==CAN_FILTER_FIFO0);
        assert(filters[i].FilterActivation==(i<first+(bus==1?2u:3u)?ENABLE:DISABLE));
    }
    if (bus==1) {
        for (unsigned type:{2u,24u}) for(unsigned mode=0;mode<4;++mode) {
            const auto id=((type<<24u)|(mode<<22u)|(11u<<8u)|0xfdu)<<3u;
            const auto bank=type==2?0u:1u;
            assert(accepts(bank,id|4u));
            assert(!accepts(bank,id|6u) && !accepts(bank,id));
            assert(!accepts(bank,(id^8u)|4u) && !accepts(bank,(id^2048u)|4u));
        }
    } else for(unsigned id=0;id<=0x7ff;++id) {
        assert(accepts(14,id<<21u)==(id==0x204));
        assert(!accepts(14,(id<<21u)|2u));
        assert(!accepts(14,(id<<21u)|4u));
    }
}
constexpr SixAxisBenchConfig sixCfg{{{11,12,13,14},0xfd},
    {.2f,.2f,.2f,.2f,.2f,.2f},8,50000,12000,6000,true};
constexpr float sixOutput[6]{.1f,-.1f,.1f,-.1f,.1f,-.1f};
BF446_BenchResult sixService(unsigned seq,bool permit=true,bool start=false,bool stop=false,
                            const float* output=sixOutput){
    const auto result=balancing_f446_six_axis_bench_service(seq,permit,start,stop,output);
    for(unsigned bus:{1u,2u})for(unsigned i=0;i<3;++i)
        if(regs(bus).sTxMailBox[i].TIR&CAN_TI0R_TXRQ)regs(bus).TSR.bits&=~(CAN_TSR_TME0<<i);
    return result;
}
void sixFeedback(unsigned mode){
    for(unsigned id=11;id<=14;++id){rs(id,0xfd,mode);assert(balancing_f446_bench_capture_irq(1));}
    for(unsigned id:{0x201u,0x202u}){rx(2,id,false);assert(balancing_f446_bench_capture_irq(2));}
}
BF446_BenchResult sixNext(unsigned seq,unsigned mode,bool permit=true,bool start=false,bool stop=false,
                         const float* output=sixOutput){
    advance(100);finish(1);finish(2);advance(100);sixFeedback(mode);
    advance(1800);return sixService(seq,permit,start,stop,output);
}
void testSix(CAN_HandleTypeDef& h1,CAN_HandleTypeDef& h2,const char* mode){
    sixMode=true;
    assert(!startCanSixAxisBench(&h2,&h1,sixCfg));
    assert(!startCanSixAxisBench(&h1,&h2,{}));
    if(!std::strcmp(mode,"--six-axis-failures")){
        failFilter=17;
        assert(!startCanSixAxisBench(&h1,&h2,sixCfg)&&startCalls==0);
        failFilter=-1;failStartBus=1;
        assert(!startCanSixAxisBench(&h1,&h2,sixCfg)&&stopCalls==2);
        failStartBus=-1;failNotificationBus=1;
        assert(!startCanSixAxisBench(&h1,&h2,sixCfg)&&stopCalls==4);
        assert(!notifications[0]&&!notifications[1]&&!canSixAxisBenchSummary());
        assert(!balancing_f446_bench_capture_irq(1)&&!balancing_f446_bench_capture_irq(2));
        failNotificationBus=-1;
        assert(startCanSixAxisBench(&h1,&h2,sixCfg));
        return;
    }
    if(!std::strcmp(mode,"--six-axis-rollback")){
        failNotificationBus=1;failRollback=true;
        assert(!startCanSixAxisBench(&h1,&h2,sixCfg)&&stopCalls==2);
        failNotificationBus=-1;failRollback=false;h1.State=h2.State=HAL_CAN_STATE_READY;
        assert(!startCanSixAxisBench(&h1,&h2,sixCfg)&&!startCanBench(&h1,&h2,rsCfg));
        assert(!canSixAxisBenchSummary()&&!notifications[0]&&!notifications[1]);
        return;
    }
    dwt.CYCCNT=0xffff0000u;
    assert(startCanSixAxisBench(&h1,&h2,sixCfg));
    assert(!startCanBench(&h1,&h2,rsCfg)&&!startCanSixAxisBench(&h1,&h2,sixCfg));
    assert(!canBenchSummary()&&canSixAxisBenchSummary()&&startCalls==2&&filterCalls==28);
    for(unsigned bank=0;bank<28;++bank){
        assert(filters[bank].SlaveStartFilterBank==14);
        assert(filters[bank].FilterActivation==((bank<8||(bank>=14&&bank<18))?ENABLE:DISABLE));
    }
    for(unsigned i=0;i<8;++i){
        const auto word=(((i%2?24u:2u)<<24u)|((11u+i/2)<<8u)|0xfd)<<3u;
        assert(accepts(i,word|4u)&&!accepts(i,word|6u)&&!accepts(i,word));
        assert(!accepts(i,(word^8u)|4u)&&!accepts(i,(word^2048u)|4u));
    }
    for(unsigned i=0;i<2;++i)assert(accepts(14+i,(0x201u+i)<<21u));
    for(unsigned i=0;i<2;++i){
        using namespace balancing::protocol;
        const auto id=encodeId({0,DataType::Common,i?NodeId::Pi:NodeId::F303,NodeId::Broadcast,1});
        assert(id&&accepts(16+i,(*id<<3u)|4u)&&!accepts(16+i,(*id<<3u)|6u));
    }
    const bool withWatchdog=std::strcmp(mode,"--six-axis-no-iwdg")!=0;
    if(withWatchdog){
        balancing_f446_watchdog_capture_reset_flags();
        assert(startF446Watchdog({true,true,32,499})==BF446_WATCHDOG_STARTED);
    }
    assert(sixService(1,true,true)==BF446_BENCH_REJECTED);
    assert(pending(1)==3&&pending(2)==1);
    sixNext(2,0);sixNext(3,0);
    assert(canSixAxisBenchSummary()->state==BenchState::Idle);
    assert(!bindBenchWatchdog({nullptr,[](void*) noexcept{return true;},true}));
    // 旧単軸ABIから6軸の開始はできない。
    advance(100);finish(1);finish(2);advance(100);sixFeedback(0);advance(1800);
    assert(service(4,true)==BF446_BENCH_REJECTED);
    if(!std::strcmp(mode,"--six-axis-candidate")){
        advance(100);finish(1);finish(2);advance(100);sixFeedback(0);advance(1800);
        injectCandidateFrames();
        assert(sixService(5)==BF446_BENCH_NO_OPERATION);
        assert(canSixAxisBenchSummary()->state==BenchState::Idle && !pending(1));
        for(const auto& box:regs(2).sTxMailBox) if(box.TIR&CAN_TI0R_TXRQ)
            assert((box.TIR>>21u)==0x200u && box.TDLR==0 && box.TDHR==0);
        return;
    }
    if(!std::strcmp(mode,"--six-axis-start-fault")){
        // 開始要求を受理できる周期でも、その周期のIWDG更新失敗は成功と報告しない。
        iwdgRefreshResult=HAL_ERROR;
        const auto result=sixNext(5,0,true,true);
        assert(canSixAxisBenchSummary()->state==BenchState::Fault);
        assert(f446WatchdogSummary().refreshFailed);
        assert(result==BF446_BENCH_REJECTED);
        iwdgRefreshResult=HAL_OK;
        assert(sixNext(6,0,true,true)==BF446_BENCH_REJECTED);
        assert(canSixAxisBenchSummary()->state==BenchState::Fault);
        return;
    }
    if(!std::strcmp(mode,"--six-axis-input-boundary")){
        // 許可・入力値・操作イベントを独立に検査する。全て人工HALの周期入力。
        assert(sixNext(5,0,false,true)==BF446_BENCH_REJECTED);
        assert(sixNext(6,0,true,true,false,nullptr)==BF446_BENCH_REJECTED);
        float invalid[6]{.1f,.1f,.1f,.1f,.1f,std::numeric_limits<float>::quiet_NaN()};
        assert(sixNext(7,0,true,true,false,invalid)==BF446_BENCH_REJECTED);
        assert(sixNext(8,0,true,true,true,nullptr)==BF446_BENCH_STOP_REQUESTED);
        assert(sixNext(9,0,true,false,false,nullptr)==BF446_BENCH_NO_OPERATION);
        assert(canSixAxisBenchSummary()->state==BenchState::Idle);
        assert(sixNext(10,0,true,true)==BF446_BENCH_STARTED);
        assert(sixNext(11,2,true,true)==BF446_BENCH_REJECTED);
        sixNext(12,2);
        assert(canSixAxisBenchSummary()->state==BenchState::Pulsing);
        // 開始と停止が競合しても停止優先。ポインタは参照しない。
        assert(sixNext(13,2,true,true,true,nullptr)==BF446_BENCH_STOP_REQUESTED);
        assert(canSixAxisBenchSummary()->state==BenchState::Stopping);
        for(unsigned seq=14;seq<=19;++seq)
            assert(sixNext(seq,0,true,false,false,nullptr)==BF446_BENCH_NO_OPERATION);
        assert(canSixAxisBenchSummary()->state==BenchState::Idle);
        return;
    }
    const auto startResult=sixNext(5,0,true,true);
    assert(startResult==(withWatchdog?BF446_BENCH_STARTED:BF446_BENCH_REJECTED));
    if(!withWatchdog){
        assert(canSixAxisBenchSummary()->state==BenchState::Idle);
        assert(!pending(1)&&iwdgRefreshCalls==0);
        return;
    }
    assert(canSixAxisBenchSummary()->state==BenchState::Enabling);
    sixNext(6,2);sixNext(7,2);
    assert(canSixAxisBenchSummary()->state==BenchState::Pulsing);
    assert(pending(1)>0&&pending(2)==1&&iwdgRefreshCalls==7);
    if(!std::strcmp(mode,"--six-axis-permit-loss")){
        // 一周期でも許可が消えればFAULT。復帰した許可や明示開始で再開しない。
        const auto before=canSixAxisBenchSummary()->tx[4].sent;
        assert(sixNext(8,2,false,false,false,nullptr)==BF446_BENCH_NO_OPERATION);
        assert(canSixAxisBenchSummary()->state==BenchState::Fault);
        for(unsigned seq=9;seq<=14;++seq){
            assert(sixNext(seq,0,true,true)==BF446_BENCH_REJECTED);
            // 旧非ゼロは前周期のfinishで終端済み。新規受付は停止/ゼロだけ。
            for(const auto& box:regs(1).sTxMailBox) if(box.TIR&CAN_TI0R_TXRQ)
                assert((box.TIR>>27u)==4u);
            for(const auto& box:regs(2).sTxMailBox) if(box.TIR&CAN_TI0R_TXRQ)
                assert((box.TIR>>21u)==0x200u && box.TDLR==0 && box.TDHR==0);
        }
        const auto summary=canSixAxisBenchSummary();
        assert(summary->state==BenchState::Fault);
        // 周期末には次のゼロが受付中なのでstopDeliveryReadyは要求しない。
        // 各RS06の停止送達後のReset確認と、車輪のゼロ送達累計を照合する。
        for(const auto& axis:summary->rs06) assert(axis.disableConfirmed);
        assert(summary->tx[4].sent>before+1); // 旧非ゼロ1件の終端だけでは不足
        return;
    }
    // IWDG更新失敗は永久に駆動許可を失う。
    iwdgRefreshResult=HAL_ERROR;
    sixNext(8,2);
    assert(canSixAxisBenchSummary()->state==BenchState::Fault&&f446WatchdogSummary().refreshFailed);
    iwdgRefreshResult=HAL_OK;
    sixNext(9,0,true,true);
    assert(canSixAxisBenchSummary()->state==BenchState::Fault);
    assert(iwdgRefreshCalls==8);
}
}
TestDwtRegisters* DWT=&dwt;
TestCoreDebugRegisters* CoreDebug=&debug;
CAN_TypeDef* CAN1=&can1;
CAN_TypeDef* CAN2=&can2;
std::uint32_t SystemCoreClock=168000000;
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __enable_irq(){primask=0;}
void __set_PRIMASK(std::uint32_t v){primask=v;}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* h,const CAN_FilterTypeDef* f) {
    assert(h->State==HAL_CAN_STATE_READY && (f->FilterBank<14)==(index(h)==0));
    ++filterCalls;filters[f->FilterBank]=*f;
    return int(f->FilterBank)==failFilter?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* h) {
    ++startCalls;h->State=HAL_CAN_STATE_LISTENING;
    return failStart||int(index(h))==failStartBus?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* h) {
    ++stopCalls;assert(!notifications[index(h)]);
    if(failRollback)return HAL_ERROR;
    h->State=HAL_CAN_STATE_READY;return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* h,std::uint32_t mask) {
    auto i=index(h);notifications[i]=mask;
    // IRQ during activation has a valid port but no published main-loop state.
    assert(!canBenchSummary());
    if(i==0)rs();else rx(2,0x204,false);
    assert(balancing_f446_bench_capture_irq(i+1));
    assert(balancing_f446_bench_capture_irq(2-i)==(sixMode||rsStopMode));
    assert(!canSixAxisBenchSummary());
    return failNotification||int(i)==failNotificationBus?HAL_ERROR:HAL_OK;
}
void __HAL_CAN_DISABLE_IT(CAN_HandleTypeDef* h,std::uint32_t mask){notifications[index(h)]&=~mask;}

int main(int argc,char** argv) {
    assert(argc==2);
    const auto mode=argv[1];
    CAN_HandleTypeDef h1{CAN1,HAL_CAN_STATE_READY},h2{CAN2,HAL_CAN_STATE_READY};
    // Checked-in default is intentionally disabled. No filter, clock, or bus activity.
    assert(!balancing_f446_bench_start(&h1,&h2));
    assert(!startCanBench(&h2,&h1,rsCfg));
    assert(!canBenchSummary() && !balancing_f446_bench_capture_irq(1));
    assert(operation(1,true)==BF446_BENCH_REJECTED);
    assert(operation(1,false,true)==BF446_BENCH_REJECTED);
    assert(service(1)==BF446_BENCH_NO_OPERATION);assert(!filterCalls && !startCalls && !pending(1) && !pending(2));
    if(!std::strncmp(mode,"--candidate-",12)){
        testCandidateSingle(h1,h2,!std::strcmp(mode,"--candidate-rs"));
        std::puts("PASS unapproved candidate frames cannot start single-axis bench");
        return 0;
    }
    if(!std::strncmp(mode,"--rs-estop-",11)){
        testRsStop(h1,h2,mode);
        std::puts("PASS RS06 explicit CAN2 stop receiver and isolation");
        return 0;
    }
    if(!std::strncmp(mode,"--wheel-estop-",14)){
        testWheelEstop(h1,h2,!std::strcmp(mode,"--wheel-estop-pi"));
        std::puts("PASS wheel bench existing CAN2 ESTOP and no restart");
        return 0;
    }
    if(!std::strncmp(mode,"--single-permit-",16)){
        testSinglePermit(h1,h2,mode);
        std::puts("PASS single-axis external permit and watchdog boundary");
        return 0;
    }
    if(!std::strncmp(mode,"--single-watchdog-",18)){
        testSingleWatchdog(h1,h2,!std::strcmp(mode,"--single-watchdog-start-rs")?1u:2u,
                           !std::strcmp(mode,"--single-watchdog-active-wheel"));
        std::puts("PASS single-axis watchdog failure, start response, stop and no restart");
        return 0;
    }
    if(!std::strncmp(mode,"--six-axis",10)){
        testSix(h1,h2,mode);
        std::puts("PASS six-axis bench runtime selection, filters, IRQ, watchdog and rollback");
        return 0;
    }
    if(!std::strcmp(mode,"--operation-rs") || !std::strcmp(mode,"--operation-wheel") ||
       !std::strcmp(mode,"--operation-fault")) {
        testOperation(h1,h2,!std::strcmp(mode,"--operation-rs")?1u:2u,
                      !std::strcmp(mode,"--operation-fault"));
        std::puts("PASS: one-shot bench operation after RX/TX collection, stop priority and cycle guards");
        return 0;
    } else if(!std::strcmp(mode,"--iwdg")) {
        RCC->CSR=RCC_CSR_IWDGRSTF;
        balancing_f446_watchdog_capture_reset_flags();
        assert(startCanBench(&h1,&h2,wheelCfg));
        assert(startF446Watchdog({true,true,32,499})==BF446_WATCHDOG_STARTED);
        assert(iwdgInitCalls==1 && iwdgRefreshCalls==0 && resetClearCalls==1);
        service(1);assert(iwdgRefreshCalls==1);expectStop(2);
        advance(100);finish(2);assert(iwdgRefreshCalls==1); // IRQだけでは更新しない
        advance(1900);service(2);assert(iwdgRefreshCalls==2);
        service(3);assert(iwdgRefreshCalls==2); // DWT停止
        assert(canBenchSummary()->state==BenchState::Fault);
        assert(!bindBenchWatchdog({nullptr,[](void*) noexcept{return true;},true}));
        advance(4000);service(4);assert(iwdgRefreshCalls==2); // 欠落番号
        advance(2000);service(5);assert(iwdgRefreshCalls==3); // FAULT停止処理完了
        iwdgRefreshResult=HAL_ERROR;
        advance(2000);service(6);assert(iwdgRefreshCalls==4 && f446WatchdogSummary().refreshFailed);
        iwdgRefreshResult=HAL_OK;
        advance(2000);service(7);assert(iwdgRefreshCalls==4);
    } else if(!std::strcmp(mode,"--failures")) {
        dwt.CTRL=DWT_CTRL_NOCYCCNT_Msk;
        assert(!startCanBench(&h1,&h2,rsCfg));dwt.CTRL=0;
        failFilter=1;assert(!startCanBench(&h1,&h2,rsCfg) && !startCalls);
        failFilter=-1;failStart=true;assert(!startCanBench(&h1,&h2,rsCfg) && stopCalls==1);
        failStart=false;failNotification=true;assert(!startCanBench(&h1,&h2,rsCfg) && stopCalls==2);
        assert(!notifications[0] && !canBenchSummary() && !balancing_f446_bench_capture_irq(1));
        failNotification=false;assert(startCanBench(&h1,&h2,rsCfg));
        service(1);expectStop(1);
    } else if(!std::strcmp(mode,"--rollback")) {
        failNotification=failRollback=true;
        assert(!startCanBench(&h1,&h2,wheelCfg) && stopCalls==1 && !notifications[1]);
        failNotification=failRollback=false;h2.State=HAL_CAN_STATE_READY;
        assert(!startCanBench(&h1,&h2,wheelCfg) && startCalls==1);
        service(1);assert(!pending(1)&&!pending(2));
    } else {
        const bool gap=!std::strcmp(mode,"--gap");
        const unsigned bus=!std::strcmp(mode,"--rs")?1u:2u;
        // Start near the 32-bit DWT wrap and use an artificial verified configuration.
        dwt.CYCCNT=0xffff0000u;
        assert(startCanBench(&h1,&h2,bus==1?rsCfg:wheelCfg));
        assert(!startCanBench(&h1,&h2,bus==1?wheelCfg:rsCfg));
        assert(startCalls==1 && notifications[bus-1] && !notifications[2-bus]);
        assert((bus==1?h2:h1).State==HAL_CAN_STATE_READY);
        testFilters(bus);
        assert(!pending(bus));
        service(0xffffffffu);expectStop(bus);
        advance(100);finish(bus);
        advance(100);
        if(bus==1)rs();else rx(2,0x204,false);
        assert(balancing_f446_bench_capture_irq(bus));
        advance(1800);service(0);
        auto result=canBenchSummary();
        assert(result && result->state==BenchState::Idle && result->stopSent && result->feedbackFresh);
        if(bus==2 && pending(bus))expectStop(bus);
        if (gap) {
            if(pending(bus)){expectStop(bus);advance(100);finish(bus);}
            advance(3900);service(2); // one lost event, <6ms
            assert(canBenchSummary()->state==BenchState::Idle);
            if(pending(bus)){expectStop(bus);advance(100);finish(bus);}
            advance(5900);service(5); // 3 intervals, 6ms
            assert(canBenchSummary()->state==BenchState::Fault);
        } else {
            // A stalled DWT with a new TIM7 sequence latches the bench fault.
            service(1);
            assert(canBenchSummary()->state==BenchState::Fault);
            if(pending(bus)){expectStop(bus);advance(100);finish(bus);}
            advance(1900);service(2);
            if(pending(bus))expectStop(bus);
            regs(bus).RF0R.flags=CAN_RF0R_FOVR0;regs(bus).ESR=CAN_ESR_BOFF;
            assert(balancing_f446_bench_capture_irq(bus));
            advance(2000);service(3);
            assert(canBenchSummary()->state==BenchState::Fault && canBenchSummary()->busOff);
        }
        if(pending(bus))expectStop(bus);
        assert(!pending(3-bus));
    }
    std::puts("PASS: isolated bench startup, IRQ, rollback and zero-only service");
}
