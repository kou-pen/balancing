#include "balancing/power/F303CanCycle.hpp"
#include <algorithm>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <vector>

using namespace balancing;
using namespace balancing::power;
using namespace balancing::protocol;
#define CHECK(x) do { if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)
namespace {
struct Rx { CAN_RxHeaderTypeDef header{}; std::array<std::uint8_t,8> bytes{}; };
std::deque<Rx> fifo;
std::vector<CAN_FilterTypeDef> filters;
std::vector<CanFrame> sent;
bool readFail{}, writeFail{};
int failBank{-1};
unsigned freeMailboxes{3};
std::uint32_t pendingMask{}, nowMs{}, tsr{};
bool completeDuringSubmit{}, liveBusOff{};
void terminal(unsigned index, unsigned flags) {
    CHECK(pendingMask & (1u << index));
    pendingMask &= ~(1u << index);
    ++freeMailboxes;
    tsr |= (1u | flags) << (index*8);
}
void finishAll(unsigned flags=2) {
    for(unsigned i=0;i<3;++i) if(pendingMask & (1u<<i)) terminal(i, flags);
}
std::uint32_t primask{}, notificationMask{}, abortCount{};
bool notificationFail{}, startFail{}, abortFail{};
unsigned startCalls{}, stopCalls{}, deinitCalls{};
void clearFixture() {
    fifo.clear(); filters.clear(); sent.clear();
    readFail=writeFail=notificationFail=startFail=abortFail=false;
    failBank=-1; freeMailboxes=3;
    pendingMask=nowMs=tsr=0; completeDuringSubmit=liveBusOff=false;
    primask=notificationMask=abortCount=startCalls=stopCalls=deinitCalls=0;
}
void inject(CanFrame f, std::uint32_t rtr=CAN_RTR_DATA, std::uint32_t dlc=255) {
    Rx rx{};
    rx.header.ExtId=f.id;
    rx.header.IDE=f.extended?CAN_ID_EXT:0;
    rx.header.RTR=rtr;
    rx.header.DLC=dlc==255?f.dlc:dlc;
    rx.bytes=f.data;
    fifo.push_back(rx);
}
}
std::uint32_t HAL_GetTick() { return nowMs; }
bool __HAL_CAN_GET_FLAG(CAN_HandleTypeDef*, std::uint32_t f) {
    return f==CAN_FLAG_BOF ? liveBusOff : (tsr & (1u << (f & 31u)))!=0;
}
void __HAL_CAN_CLEAR_FLAG(CAN_HandleTypeDef*, std::uint32_t f) {
    // RQCP W1C clears the four terminal flags of that mailbox.
    CHECK((f & 7u)==0); tsr &= ~(15u << (f & 31u));
}
std::uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask=1; }
void __set_PRIMASK(std::uint32_t p) { primask=p; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, std::uint32_t flags) {
    if(notificationFail) return HAL_ERROR;
    notificationMask=flags; return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef* can, std::uint32_t flags) {
    if(can->State==HAL_CAN_STATE_ERROR) return HAL_ERROR;
    notificationMask &= ~flags; return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* can) {
    ++startCalls;
    // 実CubeF3 HALはタイムアウト時にERRORを設定する。
    can->State=startFail?HAL_CAN_STATE_ERROR:HAL_CAN_STATE_LISTENING;
    return startFail?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* can) {
    ++stopCalls;
    if(can->State!=HAL_CAN_STATE_LISTENING) return HAL_ERROR;
    can->State=HAL_CAN_STATE_READY; return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_DeInit(CAN_HandleTypeDef* can) {
    ++deinitCalls; (void)HAL_CAN_Stop(can);
    notificationMask=0; can->State=HAL_CAN_STATE_RESET; return HAL_OK;
}
std::uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*, std::uint32_t mask) {
    CHECK(mask && mask<=7); return (pendingMask & mask)!=0;
}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*, std::uint32_t mask) {
    CHECK(mask && mask<=7); ++abortCount;
    // 取消要求と完了を分離する。freeMailboxesは試験側が完了を通知する。
    return abortFail?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef* f) {
    if (static_cast<int>(f->FilterBank)==failBank) return HAL_ERROR;
    filters.push_back(*f); return HAL_OK;
}
std::uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef* c) { return c->ErrorCode; }
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, std::uint32_t f) {
    CHECK(f==CAN_RX_FIFO0); return static_cast<std::uint32_t>(fifo.size());
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, std::uint32_t f, CAN_RxHeaderTypeDef* h, std::uint8_t* d) {
    CHECK(f==CAN_RX_FIFO0);
    if (readFail || fifo.empty()) return HAL_ERROR;
    *h=fifo.front().header;
    std::copy(fifo.front().bytes.begin(),fifo.front().bytes.end(),d);
    fifo.pop_front(); return HAL_OK;
}
std::uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*) { return freeMailboxes; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef* h,
                                     const std::uint8_t* d, std::uint32_t* mailbox) {
    CHECK(h->IDE==CAN_ID_EXT && h->RTR==CAN_RTR_DATA && h->TransmitGlobalTime==DISABLE);
    if (writeFail) return HAL_ERROR;
    if (completeDuringSubmit) { terminal(0,2); completeDuringSubmit=false; }
    CHECK(freeMailboxes>0);
    CanFrame frame{}; frame.id=h->ExtId; frame.extended=true; frame.dlc=static_cast<std::uint8_t>(h->DLC);
    std::copy_n(d,8,frame.data.begin()); sent.push_back(frame);
    unsigned index=0;
    while(pendingMask & (1u<<index)) ++index;
    CHECK(index<3);
    // 実機STM32 bxCANではTXRQ=1書込み時に当該メールボックスのRQCP/TXOK/ALST/TERRがクリアされる。
    tsr &= ~(0xffu << (index * 8));
    *mailbox=1u<<index; pendingMask|=*mailbox; --freeMailboxes; return HAL_OK;
}
namespace {
using State=balancing::power::PowerState;
// 人工校正・電圧・時間であり、実機設定には使用しない。
constexpr ApplicationConfig cycleConfig{
    {true,1.0F,2000,10000,3000,3000,1000,5000},
    {true,{0,4095,0.125F,0},{0,4095,0.125F,0},{0,4095,0.25F,-10},
     40,52,40,54,10,2000,3000},
    ResetCause::AbnormalOrUnknown,true};
struct MockBoard {
    bool reject{}, lateStop{}, allow{true}, pre{}, main{};
    unsigned calls{};
};
bool applyCycle(void* ctx,const BoardOutput& out) noexcept {
    CHECK(primask==0); // 物理適用側の短い排他はこのスタブでは不要。
    auto& board=*static_cast<MockBoard*>(ctx);
    ++board.calls;
    board.pre=!board.reject && out.prechargeOn;
    board.main=!board.reject && out.mainOn;
    if(board.lateStop) {
        inject(*encodeEmergencyStop(NodeId::Pi));
        // IRQを発火させず、メインのFIFO回収だけで停止を検出する状況。
        board.lateStop=false;
    }
    return !board.reject;
}
void forceOffCycle(void* ctx) noexcept {
    CHECK(primask==1);
    auto& board=*static_cast<MockBoard*>(ctx);
    board.pre=board.main=false;
}
bool commitCycle(void* ctx) noexcept {
    CHECK(primask==1);
    return static_cast<MockBoard*>(ctx)->allow;
}
CycleInput input(std::uint64_t t,std::uint16_t bus=376) {
    CycleInput i{};
    i.pendingTicks=1; i.nowUs=t;
    i.adc={true,384,bus,40,t};
    i.estopOk=true; i.hardwareFault=false; i.shutdownPending=false;
    return i;
}
void testCycle() {
    clearFixture();
    {
        CAN_HandleTypeDef can{};
        F303CanPort port;
        CHECK(port.configure(can));
        notificationFail=true;
        CHECK(!port.start(5) && startCalls==0);
        notificationFail=false;
        CHECK(port.configure(can));
        startFail=true;
        CHECK(!port.start(5) && startCalls==1 && stopCalls==1 && deinitCalls==1 && notificationMask==0);
        CHECK(can.State==HAL_CAN_STATE_RESET && !port.configure(can));
    }
    clearFixture();
    {
        CAN_HandleTypeDef can{};
        F303CanPort port;
        CHECK(port.configure(can) && port.start(5));
        CHECK(notificationMask==(CAN_IT_RX_FIFO0_MSG_PENDING|CAN_IT_RX_FIFO0_OVERRUN|CAN_IT_BUSOFF|CAN_IT_ERROR));
        Application app(cycleConfig);
        MockBoard board;
        auto run=[&](CycleInput i){nowMs=static_cast<std::uint32_t>(i.nowUs/1000); F303CanCycleResult r{}; runF303CanCycle(app,port,i,r,applyCycle,commitCycle,forceOffCycle,&board); return r;};
        inject(*encodePowerRequest({NodeId::F446,PowerRequestKind::On,123}));
        port.capture(); // CAN IRQを模擬。
        auto i=input(0,0); i.pendingTicks=0;
        CHECK(!run(i).cycle.ran && sent.empty() && board.calls==0);
        auto r=run(input(0,0));
        CHECK(r.cycle.completed && r.cycle.power.state==State::Precharge && board.pre && !board.main);
        CHECK(r.submitted==2 && sent.size()==2 && primask==0);
        CHECK(decodePowerStatus(sent[0])->state==WirePowerState::Precharge);
        auto reply=decodePowerResult(sent[1]);
        CHECK(reply && reply->requestId==123 && reply->result==ResultCode::Accepted);
        finishAll();
        for(std::uint64_t t=1000;t<=3000;t+=1000) {
            r=run(input(t)); CHECK(r.cycle.completed && r.submitted==0);
        }
        CHECK(board.pre && board.main);
        for(std::uint64_t t=4000;t<7000;t+=1000) {
            r=run(input(t));
            CHECK(r.cycle.completed && r.cycle.power.state==State::Precharge &&
                  !board.pre && board.main && r.submitted==0);
        }
        r=run(input(7000));
        CHECK(r.cycle.power.state==State::On && !board.pre && board.main && r.submitted==1);
        CHECK(decodePowerStatus(sent.back())->state==WirePowerState::On);
        // 旧ONメールボックスが残った状態でOFFを受信。取消要求後も
        // 取消完了を観測するまで新しい候補を投入しない。
        inject(*encodePowerRequest({NodeId::Pi,PowerRequestKind::Off,124}));
        r=run(input(8000));
        CHECK(r.cycle.power.state==State::Off && !board.pre && !board.main);
        CHECK(r.submitted==0 && abortCount==1);
        finishAll(0); // 模擬取消終端。
        // OFF状態の最新報告は100ms待たずに再生成する。
        r=run(input(8500)); // 人工時刻、取消終端回収
        CHECK(r.submitted==1 && decodePowerStatus(sent.back())->state==WirePowerState::Off);
        finishAll();
        inject(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,125}));
        r=run(input(9000,0));
        CHECK(r.cycle.power.state==State::Precharge && r.submitted==2);
        finishAll();
        // 適用中に新規停止が到着したら古い候補を外へ出さず、次周期で消費。
        inject(*encodePowerRequest({NodeId::F446,PowerRequestKind::On,126}));
        board.lateStop=true;
        const auto sentBefore=sent.size();
        r=run(input(10000));
        CHECK(r.suppressed && r.submitted==0 && sent.size()==sentBefore);
        CHECK(!board.pre && !board.main); // 同周期のFIFO回収でOFF、次のtickを待たない。
        r=run(input(11000));
        CHECK(r.cycle.power.state==State::Fault && !board.pre && !board.main);
        CHECK(r.submitted==1 && decodePowerStatus(sent.back())->state==WirePowerState::Fault);
        finishAll();
        // 明示許可なし、周期欠落、GPIO適用失敗では送信不可。
        inject(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,127}));
        board.allow=false;
        r=run(input(12000,0)); CHECK(r.suppressed && r.submitted==0);
        board.allow=true;
        i=input(13000); i.pendingTicks=2;
        r=run(i); CHECK(!r.cycle.completed && r.suppressed && r.submitted==0);
        board.reject=true;
        r=run(input(14000)); CHECK(!r.cycle.completed && r.suppressed && r.submitted==0);
        CHECK(!board.pre && !board.main && primask==0);
    }
    clearFixture();
    {
        CAN_HandleTypeDef can{};
        F303CanPort port;
        CHECK(port.configure(can) && port.start(5));
        Application app; MockBoard board;
        inject(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,7}));
        auto i0=input(0); F303CanCycleResult r{};
        runF303CanCycle(app,port,i0,r,nullptr,nullptr,nullptr,nullptr);
        CHECK(r.suppressed && !r.cycle.completed && sent.empty());
        auto i1=input(1000);
        runF303CanCycle(app,port,i1,r,applyCycle,nullptr,forceOffCycle,&board);
        CHECK(r.suppressed && r.submitted==0 && sent.empty() && !board.pre && !board.main);
    }
    clearFixture();
    {
        CAN_HandleTypeDef can{};
        F303CanPort port;
        CHECK(port.configure(can) && port.start(5));
        Application app(cycleConfig); MockBoard board;
        auto run=[&](CycleInput i){nowMs=static_cast<std::uint32_t>(i.nowUs/1000); F303CanCycleResult r{}; runF303CanCycle(app,port,i,r,applyCycle,commitCycle,forceOffCycle,&board); return r;};
        inject(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,10}));
        auto r=run(input(0,0));
        CHECK(r.submitted==2);
        auto stopInput=input(1000); stopInput.estopOk=false; stopInput.shutdownPending=true;
        r=run(stopInput); CHECK(r.submitted==0 && !board.pre && !board.main && abortCount==1);
        finishAll(0);
        stopInput=input(2000); stopInput.estopOk=false; stopInput.shutdownPending=true;
        r=run(stopInput);
        CHECK(r.submitted==2 && decodeEmergencyStop(sent[sent.size()-2])==NodeId::F303);
        CHECK(decodePowerStatus(sent.back())->state==WirePowerState::Off);
        stopInput=input(3000); stopInput.estopOk=false; stopInput.shutdownPending=true;
        r=run(stopInput);
        CHECK(r.submitted==0 && abortCount==1); // 持続停止で通知自身を取消さない。
        terminal(0,8); terminal(1,2); // 停止通知の失敗、状態報告は成功。
        stopInput=input(4000); stopInput.estopOk=false; stopInput.shutdownPending=true;
        r=run(stopInput);
        CHECK(r.terminals.emergencyLost && r.submitted==1 && decodeEmergencyStop(sent.back())==NodeId::F303);
        finishAll();
        stopInput=input(5000); stopInput.estopOk=false; stopInput.shutdownPending=true;
        r=run(stopInput); CHECK(r.submitted==0);
    }
    clearFixture();
    {
        // F303-NEW-4: EMERGENCY_STOP受付後にstatus送信でcommit拒否されてもESTOPメールボックスは取消さない。
        CAN_HandleTypeDef can{};
        F303CanPort port;
        CHECK(port.configure(can) && port.start(5));
        Application app(cycleConfig); MockBoard board;
        auto stopInput=input(0); stopInput.estopOk=false; stopInput.shutdownPending=true;
        static unsigned commitChecks=0; commitChecks=0;
        auto splitCommit=[](void* ctx) noexcept {
            CHECK(primask==1);
            ++commitChecks;
            // 1回目(F303CanCycle内事前確認), 2回目(emergency送信直前)は許可し、
            // 3回目(status送信直前)で拒否する。
            return commitChecks < 3 && static_cast<MockBoard*>(ctx)->allow;
        };
        F303CanCycleResult r{};
        runF303CanCycle(app,port,stopInput,r,applyCycle,splitCommit,forceOffCycle,&board);
        CHECK(r.suppressed && r.submitted==1 && abortCount==0);
        CHECK(decodeEmergencyStop(sent.back())==NodeId::F303);
    }
    std::cout<<"PASS F303 HAL CAN to 1kHz application and guarded TX cycle\n";
}
}
int main() {
    F303CanPort port;
    CAN_HandleTypeDef can{};
    auto on=*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,7});
    auto off=*encodePowerRequest({NodeId::F446,PowerRequestKind::Off,8});
    auto stop=*encodeEmergencyStop(NodeId::Pi);
    auto status=*PowerTxCandidate::status({WirePowerState::Fault,0,0,42});
    CHECK(port.submit(status)==CanTxSubmitResult::NotReady);
    can.Init.AutoRetransmission=DISABLE;
    CHECK(!port.configure(can) && filters.empty());
    can.Init.AutoRetransmission=ENABLE;
    can.Init.AutoBusOff=DISABLE;
    CHECK(!port.configure(can) && filters.empty());
    can.Init.AutoBusOff=ENABLE;
    failBank=2;
    CHECK(!port.configure(can) && port.submit(status)==CanTxSubmitResult::NotReady);
    filters.clear(); failBank=-1;
    CHECK(port.configure(can) && filters.size()==14);
    // ワイヤCodecと独立に決められた仕様IDを全バンクのレジスタ値と照合。
    constexpr std::array<std::uint32_t,6> ids{0x00047c01,0x0004fc01,0x04404802,0x0440c802,0x08404801,0x0840c801};
    for (unsigned i=0;i<14;++i) {
        const auto& f=filters[i];
        CHECK(f.FilterBank==i && f.FilterFIFOAssignment==CAN_FILTER_FIFO0 &&
              f.FilterMode==CAN_FILTERMODE_IDLIST && f.FilterScale==CAN_FILTERSCALE_32BIT);
        CHECK(f.FilterActivation==(i<3?CAN_FILTER_ENABLE:CAN_FILTER_DISABLE));
        if(i<3) {
            CHECK(((f.FilterIdHigh<<16)|f.FilterIdLow)==((ids[i*2]<<3)|4));
            CHECK(((f.FilterMaskIdHigh<<16)|f.FilterMaskIdLow)==((ids[i*2+1]<<3)|4));
        }
    }
    CHECK(port.submit(status)==CanTxSubmitResult::NotReady);
    CHECK(!port.start(0) && !port.start(0x80000000u));
    CHECK(port.start(5)); // 人工HAL状態。実CAN起動なし。
    inject(on); inject(off); inject(stop);
    port.capture();
    auto snap=port.take();
    CHECK(snap.rx.count==3 && !snap.rx.lost && snap.shutdown==PowerCommand::EmergencyStop);
    CHECK(decodePowerRequest(snap.rx.frames[0])->requestId==7);
    CHECK(port.take().rx.count==0 && port.take().shutdown==PowerCommand::None);
    // ハードフィルタをすり抜けた場合にもソフトで拒否。
    auto standard=on; standard.extended=false;
    inject(standard); inject(on,CAN_RTR_REMOTE); inject(on,CAN_RTR_DATA,9);
    port.capture(); CHECK(port.take().rx.count==0);
    inject(*encodeEmergencyStop(NodeId::F303)); inject(on,CAN_RTR_DATA,1); inject(status.frame());
    port.capture(); CHECK(port.take().rx.count==0);
    // 容量を超えた既知停止もラッチに残し、次周期へ古いONを持ち越さない。
    for (unsigned i=0;i<PowerCanRx::capacity;++i) inject(on);
    inject(off); inject(stop); inject(off);
    port.capture(); CHECK(fifo.size()==PowerCanRx::capacity);
    port.capture(); port.capture(); port.capture();
    snap=port.take();
    CHECK(snap.rx.count==PowerCanRx::capacity && snap.rx.lost && snap.shutdown==PowerCommand::EmergencyStop);
    CHECK(port.take().rx.count==0 && !port.take().rx.lost);
    // 周期境界に残留した受信は次周期に新規ON扱いしない。
    for (unsigned i=0;i<4;++i) inject(on);
    port.capture(); snap=port.take();
    CHECK(snap.rx.count==3 && snap.rx.lost);
    port.capture(); snap=port.take();
    CHECK(snap.rx.count==1 && snap.rx.lost);
    CHECK(!port.take().rx.lost);
    inject(on); readFail=true; port.capture(); CHECK(port.take().rx.lost);
    readFail=false; fifo.clear();
    // HALのstickyエラーを試験側で消さず、欠落を一度記録した後の復帰を確認。
    can.ErrorCode=HAL_CAN_ERROR_RX_FOV0; port.capture(); CHECK(port.take().rx.lost);
    CHECK(!(can.ErrorCode & HAL_CAN_ERROR_RX_FOV0));
    port.capture(); CHECK(!port.take().rx.lost);
    // onError()もsticky RX_FOV0を消費し、次周期への二重計上を防ぐ。
    can.ErrorCode=HAL_CAN_ERROR_RX_FOV0; port.onError(); CHECK(!(can.ErrorCode & HAL_CAN_ERROR_RX_FOV0));
    CHECK(port.take().rx.lost);
    port.capture(); CHECK(!port.take().rx.lost);
    inject(on); port.capture(); snap=port.take();
    CHECK(!snap.rx.lost && snap.rx.count==1);
    // sticky BOFを消費しても現在のESR.BOFが立つ限り通信回復扱いしない。
    liveBusOff=true;
    can.ErrorCode=HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_BOF;
    port.capture(); CHECK(port.take().rx.lost && can.ErrorCode==0);
    port.capture(); CHECK(port.take().rx.lost && port.serviceTx().recovering);
    liveBusOff=false;
    CHECK(!port.serviceTx().recovering);
    // 復帰前に記録した欠落は次周期に一度通知してから解除する。
    port.capture(); CHECK(port.take().rx.lost);
    port.capture(); CHECK(!port.take().rx.lost);
    // 出力は型付きPowerTxCandidateのみ。不正値・空候補・満杯・HAL失敗を再送しない。
    CHECK(port.submit(PowerTxCandidate{})==CanTxSubmitResult::Invalid);
    CHECK(!PowerTxCandidate::status({static_cast<WirePowerState>(4),0,0,42}));
    const auto typed=PowerTxCandidate::status({WirePowerState::Off,0,0,42});
    CHECK(typed && typed->isStatus() && typed->isSafeStatus() && !typed->isEmergency());
    CHECK(port.submit(*typed)==CanTxSubmitResult::Accepted);
    CHECK(sent.size()==1 && decodePowerStatus(sent[0])->sequence==42);
    auto result=*PowerTxCandidate::reply({NodeId::F446,PowerRequestKind::Off,8,ResultCode::Accepted,WirePowerState::Off});
    CHECK(port.submit(result)==CanTxSubmitResult::Accepted);
    CHECK(port.submit(*PowerTxCandidate::emergency())==CanTxSubmitResult::Accepted);
    CHECK(port.submit(status)==CanTxSubmitResult::Busy && sent.size()==3);
    finishAll(); writeFail=true;
    CHECK(port.submit(status)==CanTxSubmitResult::NotReady && sent.size()==3);
    can.ErrorCode=HAL_CAN_ERROR_BOF; liveBusOff=true; writeFail=false;
    CHECK(port.submit(status)==CanTxSubmitResult::NotReady);
    CHECK(sent.size()==3 && port.serviceTx().recovering);
    liveBusOff=false; CHECK(!port.serviceTx().recovering);
    CHECK(port.submit(status)==CanTxSubmitResult::Accepted);
    finishAll();
    std::cout<<"PASS F303 CAN HAL boundary, filters, stop retention, loss and no queued retries\n";
    testCycle();
    // TX受付とは独立した終端監視。期限値5msは人工fixture。
    clearFixture();
    {
        CAN_HandleTypeDef handle{};
        F303CanPort tx;
        CHECK(tx.configure(handle) && tx.start(5));
        nowMs=100;
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        CHECK(tx.serviceTx().completed==0);
        nowMs=101; terminal(0,2);
        auto e=tx.serviceTx();
        CHECK(e.completed==1 && !e.failed && !e.expired);
        CHECK(tx.serviceTx().completed==0);
        // 3メールボックスを独立に照合し、完了順を受付順に仮定しない。
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        terminal(2,2); terminal(1,8);
        e=tx.serviceTx(); CHECK(e.completed==4 && e.failed==2);
        terminal(0,2); e=tx.serviceTx(); CHECK(e.completed==1);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        terminal(0,4); // Arbitration lost, no automatic retry.
        e=tx.serviceTx(); CHECK(e.failed==1 && !e.completed);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        terminal(0,8); e=tx.serviceTx(); CHECK(e.failed==1);
        // 32bit tick wrap; at exactly the configured deadline request abort.
        nowMs=0xfffffffeu; CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        nowMs=2; CHECK(!tx.serviceTx().expired);
        nowMs=3; e=tx.serviceTx(); CHECK(e.expired==1 && abortCount==1);
        CHECK(tx.submit(status)==CanTxSubmitResult::Busy);
        terminal(0,0); e=tx.serviceTx(); CHECK(e.cancelled==1 && !e.completed);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        nowMs=8; terminal(0,2); e=tx.serviceTx();
        CHECK(e.expired==1 && e.failed==1 && !e.completed);
        // 取消失敗中は停止ラッチを保持し、旧TXの終端は成功としない。
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        abortFail=true; tx.cancelPending(); CHECK(tx.serviceTx().unusable);
        CHECK(tx.shutdownPending() && tx.blocksCommit());
        CHECK(tx.submit(status)==CanTxSubmitResult::NotReady);
        abortFail=false; nowMs+=5;
        CHECK(tx.serviceTx().recovering);
        terminal(0,2); // 遅延TXOKは旧要求に属するので捨てる。
        e=tx.serviceTx();
        CHECK(!e.unusable && !e.recovering && !e.completed);
        CHECK(tx.take().shutdown==PowerCommand::EmergencyStop);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        finishAll(); CHECK(tx.serviceTx().completed==1);
    }
    clearFixture();
    {
        CAN_HandleTypeDef handle{};
        F303CanPort tx;
        CHECK(tx.configure(handle) && tx.start(5));
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        nowMs=5; CHECK(tx.serviceTx().expired==1);
        nowMs=10; CHECK(tx.serviceTx().unusable);
        CHECK(tx.submit(status)==CanTxSubmitResult::NotReady);
        nowMs=15; CHECK(tx.serviceTx().recovering && abortCount>=2);
        terminal(0,0);
        auto e=tx.serviceTx(); CHECK(!e.unusable && !e.recovering && !e.completed);
        CHECK(tx.take().rx.lost);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        finishAll(); CHECK(tx.serviceTx().completed==1);
    }
    clearFixture();
    {
        CAN_HandleTypeDef handle{};
        F303CanPort tx;
        CHECK(tx.configure(handle) && tx.start(5));
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        // F303-NEW-1: inspectTx()とHAL_CAN_AddTxMessage()間の極小窓で前回TXが完了しても、
        // EmergencyStop/Bus-Off回復を起こさず、かつ新規TXのRQCPを破壊しない。
        // 旧スロットは未確認失敗扱い(failed/statusLost)として再送判断を安全側に倒す。
        completeDuringSubmit=true;
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        CHECK(!tx.shutdownPending());
        auto e=tx.serviceTx(); CHECK(!e.recovering && !e.unusable && e.failed==1 && e.statusLost);
        finishAll();
        e=tx.serviceTx(); CHECK(!e.recovering && !e.unusable && e.completed==1);
    }
    clearFixture();
    {
        CAN_HandleTypeDef handle{};
        F303CanPort tx; Application app;
        CHECK(tx.configure(handle) && tx.start(5));
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        nowMs=5;
        auto i=input(5000); i.pendingTicks=0;
        F303CanCycleResult r{};
        runF303CanCycle(app,tx,i,r,nullptr,nullptr,nullptr,nullptr);
        CHECK(!r.cycle.ran && r.terminals.expired==1 && abortCount==1);
        handle.State=HAL_CAN_STATE_ERROR;
        CHECK(tx.serviceTx().unusable);
    }
    clearFixture();
    {
        CAN_HandleTypeDef handle{}; F303CanPort tx;
        CHECK(tx.configure(handle) && tx.start(5));
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        CHECK(tx.submit(*PowerTxCandidate::emergency())==CanTxSubmitResult::Accepted);
        liveBusOff=true; handle.ErrorCode=HAL_CAN_ERROR_BOF;
        tx.observeBusOff(); // IRQからの処理を模擬。旧メールボックスを即時取消。
        auto e=tx.serviceTx();
        CHECK(e.recovering && !e.unusable && e.emergencyLost && e.statusLost && abortCount==1);
        nowMs=100; CHECK(tx.serviceTx().recovering && tx.submit(status)==CanTxSubmitResult::NotReady);
        liveBusOff=false;
        CHECK(tx.submit(status)==CanTxSubmitResult::NotReady); // BOF解除だけでは旧TXを通さない。
        finishAll(0);
        e=tx.serviceTx(); CHECK(!e.recovering && !e.unusable && !e.completed);
        CHECK(tx.submit(status)==CanTxSubmitResult::Accepted);
        finishAll(); CHECK(tx.serviceTx().completed==1);
    }
    std::cout<<"PASS F303 TX terminal, expiry, wrap, cancellation, collision and bus-off recovery\n";
}
