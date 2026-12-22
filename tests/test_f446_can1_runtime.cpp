#include "balancing/device/F446Watchdog.hpp"
#include "balancing_f446_can1_bridge.h"
#include "balancing/communication/can/Can2FilterPlan.hpp"
#include "balancing_app_bridge.h"
#include "balancing/app/ApplicationObservation.hpp"
#include "sil/DriveSil.hpp"
#include "balancing/device/ImuObservation.hpp"
#include "balancing/control/filter/ImuAttitudeSource.hpp"
#include "balancing/power/application.hpp"
#include "balancing/pi/OperationGate.hpp"
#include "balancing/pi/MotionCandidate.hpp"

#ifdef NDEBUG
#undef NDEBUG
#endif

#include "sil/NonlinearCanPeer.hpp"
#include <array>
#include <cmath>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

constexpr auto notifications = CAN_IT_TX_MAILBOX_EMPTY | CAN_IT_RX_FIFO0_MSG_PENDING |
                               CAN_IT_RX_FIFO0_OVERRUN | CAN_IT_BUSOFF | CAN_IT_ERROR;
CAN_TypeDef can1{};
CAN_TypeDef can2{};
TestDwtRegisters dwt{};
TestCoreDebugRegisters debug{};
std::uint32_t primask{};
std::array<std::uint32_t, 2> enabledNotifications{};
std::array<CAN_FilterTypeDef, 28> installedFilters{};
std::size_t filterCount{};
std::size_t startCount{};
std::size_t stopCount{};
int filterFailsBank=-1;
int startFailsBus = -1;
bool startTimeout{};
int irqEnableFailsBus = -1;
bool expectSelfDefinedCan2{};

void pushReceive(unsigned motor = 11, unsigned host = 0x5a)
{
    // Type 2の運転モード報告。実機確認前のためfixtureのノードIDを使う。
    const std::uint32_t frameId = (2u << 24u) | (2u << 22u) | (motor << 8u) | host;
    can1.sFIFOMailBox[0] = {(frameId << 3u) | CAN_RI0R_IDE, 8u, 0u, 0u};
    can1.RF0R.count = 1u;
}

void pushWheel(std::uint32_t id, std::uint32_t dlc = 8u, unsigned raw = 0)
{
    can2.sFIFOMailBox[0] = {id << 21u, dlc, (raw >> 8u) | ((raw & 0xffu) << 8u), 0u};
    can2.RF0R.count = 1u;
}

std::size_t busIndex(const CAN_HandleTypeDef* handle)
{
    assert(handle->Instance == &can1 || handle->Instance == &can2);
    return handle->Instance == &can1 ? 0u : 1u;
}

// bxCAN 32bit Listは二つの照合ワードを完全一致で比較する。
// このホスト模型はHALレジスタ書込みの検査とは独立し、実機フィルタの代用ではない。
bool listAccepts(const balancing::Can2FilterPlan& plan,std::uint32_t word)
{
    for (std::size_t i=0;i<plan.count;++i) {
        const auto& pair=plan.entries[i];
        if (pair.first==word || pair.second==word) return true;
    }
    return false;
}

void testCan2FilterPlan()
{
    const auto motor=balancing::makeCan2FilterPlan(false);
    const auto full=balancing::makeCan2FilterPlan(true);
    assert(motor.count==1 && full.count==7 && full.entries.size()==7);
    assert(full.entries[0].first==0x40200000u && full.entries[0].second==0x40400000u);
    assert(motor.entries[0].first==full.entries[0].first &&
           motor.entries[0].second==full.entries[0].second);
    for (std::size_t i=1;i<motor.entries.size();++i)
        assert(motor.entries[i].first==0 && motor.entries[i].second==0);

    // 全標準ID・RTRを走査。拡張IDの同じ数値や同じ上位11bitも別物。
    for (std::uint32_t id=0;id<=0x7ffu;++id) {
        const bool expected=id==0x201u || id==0x202u;
        for (const auto& plan : {motor,full}) {
            assert(listAccepts(plan,id<<21u)==expected);
            assert(!listAccepts(plan,(id<<21u)|2u));
            assert(!listAccepts(plan,(id<<3u)|4u));
            assert(!listAccepts(plan,(id<<21u)|4u));
        }
    }

    struct Case { std::uint32_t id; bool receive; };
    // 独立した仕様表の35個から、F446の12受信IDだけを選択する。
    const Case cases[]{
        {0x00047c01u,false},{0x0004bc01u,true},{0x0004fc01u,true},
        {0x08404801u,false},{0x0840c801u,false},{0x04404802u,false},{0x0440c802u,false},
        {0x0840bc03u,true},{0x08408404u,true},{0x08408c04u,false},
        {0x0880c401u,true},{0x0880c402u,true},{0x0480c403u,true},{0x0880c404u,true},
        {0x0880c405u,true},{0x08804c06u,false},
        {0x0cc04c01u,false},{0x0cc04c02u,false},{0x0cc04c03u,false},{0x0cc04c04u,false},
        {0x0cc04c05u,false},{0x0cc04c06u,false},{0x0cc04c07u,false},{0x0cc04c08u,false},
        {0x0cc04c09u,false},{0x0cc04c0au,false},
        {0x04c04c20u,false},{0x04c04c21u,false},{0x04c04c22u,false},
        {0x0cc0c480u,true},{0x0cc0c481u,true},{0x0cc04c82u,false},
        {0x0d00c401u,true},{0x0d004c02u,false},{0x0d004c03u,false}
    };
    unsigned expectedCount=0;
    for (const auto& c:cases) {
        const auto word=(c.id<<3u)|4u;
        assert(!listAccepts(motor,word));
        assert(listAccepts(full,word)==c.receive);
        assert(!listAccepts(full,word|2u));
        if (c.receive) {
            ++expectedCount;
            // 一ビット変異が別の正規受信IDになる場合だけ通過を許す。
            for (unsigned bit=0;bit<29;++bit) {
                const auto altered=c.id^(1u<<bit);
                bool expected=false;
                for (const auto& other:cases)
                    if (other.receive && other.id==altered) expected=true;
                assert(listAccepts(full,(altered<<3u)|4u)==expected);
            }
        }
    }
    assert(expectedCount==12);
    // 全フィルタワードを逆引きし、余計なID・重複がないことも確認する。
    for (std::size_t i=1;i<full.count;++i) {
        for (auto word:{full.entries[i].first,full.entries[i].second}) {
            assert((word&7u)==4u);
            unsigned matches=0,duplicates=0;
            for (const auto& c:cases) if (c.receive && c.id==(word>>3u)) ++matches;
            for (const auto& bank:full.entries)
                duplicates+=(bank.first==word)+(bank.second==word);
            assert(matches==1 && duplicates==1);
        }
    }
}

} // namespace

TestDwtRegisters* DWT = &dwt;
TestCoreDebugRegisters* CoreDebug = &debug;
CAN_TypeDef* CAN1 = &can1;
CAN_TypeDef* CAN2 = &can2;
std::uint32_t SystemCoreClock = 168000000u;

std::uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask = 1u; }
void __enable_irq() { primask = 0u; }
void __set_PRIMASK(std::uint32_t value) { primask = value; }

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef* handle, const CAN_FilterTypeDef* filter)
{
    assert(handle->State == HAL_CAN_STATE_READY);
    assert((filter->FilterBank < 14u) == (busIndex(handle) == 0u));
    assert(filter->FilterBank < installedFilters.size());
    installedFilters[filter->FilterBank] = *filter;
    ++filterCount;
    return static_cast<int>(filter->FilterBank)==filterFailsBank ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* handle)
{
    assert(handle->State == HAL_CAN_STATE_READY && enabledNotifications[busIndex(handle)] == 0u);
    assert(installedFilters[14].FilterActivation == ENABLE);
    for (unsigned i=15;i<28;++i)
        assert(installedFilters[i].FilterActivation == (expectSelfDefinedCan2 && i<=20 ? ENABLE : DISABLE));
    ++startCount;
    if (static_cast<int>(busIndex(handle)) == startFailsBus) {
        if (startTimeout) handle->State = HAL_CAN_STATE_ERROR;
        return HAL_ERROR;
    }
    handle->State = HAL_CAN_STATE_LISTENING;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* handle)
{
    assert(enabledNotifications[busIndex(handle)] == 0u);
    ++stopCount;
    if (handle->State != HAL_CAN_STATE_LISTENING) return HAL_ERROR;
    handle->State = HAL_CAN_STATE_READY;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* handle, std::uint32_t value)
{
    assert(handle->State == HAL_CAN_STATE_LISTENING && value == notifications);
    enabledNotifications[busIndex(handle)] = value;
    if (static_cast<int>(busIndex(handle)) == irqEnableFailsBus) {
        return HAL_ERROR;
    }

    // CANが通知有効化直後に割り込む場合にも、ポートは構築済み。
    BF446Can1Snapshot unpublished1{};
    BF446Can2Snapshot unpublished2{};
    assert(!balancing_f446_can1_snapshot(&unpublished1));
    assert(!balancing_f446_can2_snapshot(&unpublished2));
    if (busIndex(handle) == 0u) {
        pushReceive();
        assert(balancing_f446_can1_capture_irq());
    } else {
        pushWheel(0x201u);
        assert(balancing_f446_can2_capture_irq());
    }
    return HAL_OK;
}

void __HAL_CAN_DISABLE_IT(CAN_HandleTypeDef* handle, std::uint32_t value)
{
    enabledNotifications[busIndex(handle)] &= ~value;
}

namespace {
bool silImu=false;
// 結合試験専用。実フィルタの結果を姿勢供給境界から渡す。
balancing::ImuAttitudeSource* filterFixture=nullptr;
nonlinear_can::Peer* nonlinearPeer=nullptr;
// 模擬姿勢の採取時刻を固定する。評価時刻を新規測定として扱わない。
std::optional<std::uint64_t> frozenImuAt;
}
balancing::ImuAttitude balancing::imuAttitude(std::uint64_t atUs) noexcept
{
    if (filterFixture) return filterFixture->attitude(atUs);
    if (!silImu) return {};
    const auto stamp=frozenImuAt.value_or(atUs);
    if(nonlinearPeer) return ImuAttitude{stamp,float(nonlinearPeer->x[4]),0,float(nonlinearPeer->x[5]),0,0,true,stamp<=atUs && atUs-stamp<50000u};
    return ImuAttitude{stamp,0.1f,0,0,0,0,true,stamp<=atUs && atUs-stamp<50000u};
}

int main(int argc, char** argv)
{
    testCan2FilterPlan();
    CAN_HandleTypeDef handle{CAN1, HAL_CAN_STATE_READY};
    CAN_HandleTypeDef handle2{CAN2, HAL_CAN_STATE_READY};
    BF446Can1Snapshot snapshot{};
    BF446Can2Snapshot wheels{};
    if (argc == 2 && std::strcmp(argv[1], "--rollback-failure") == 0) {
        // 実HALのStartタイムアウトはERRORへ遷移し、Stopが拒否される。
        // 復帰不能のCAN2を正常と公開せず、CAN1は停止し、再起動も拒否する。
        startFailsBus = 1;
        startTimeout = true;
        assert(!balancing_f446_can_start(&handle, &handle2));
        assert(handle.State == HAL_CAN_STATE_READY);
        assert(handle2.State == HAL_CAN_STATE_ERROR);
        assert(stopCount == 2u);
        assert(!balancing_f446_can1_snapshot(&snapshot));
        assert(!balancing_f446_can2_snapshot(&wheels));
        assert(!balancing_f446_can1_capture_irq() && !balancing_f446_can2_capture_irq());
        assert(enabledNotifications[0] == 0u && enabledNotifications[1] == 0u);
        // 外からREADYへ変更されても、不明なハード状態で起動し直さない。
        handle2.State = HAL_CAN_STATE_READY;
        startFailsBus = -1;
        const auto attempts = startCount;
        assert(!balancing_f446_can_start(&handle, &handle2));
        assert(startCount == attempts);
        std::puts("PASS: failed CAN2 rollback is latched");
        return 0;
    }

    using namespace balancing;
    struct MockUsbHost {
        UsbHostEvent event{};
        UsbTransferToken token{};
        unsigned starts{},polls{},submits{};
        std::uint64_t submittedAt{};
        bool pending{};
        bool failSubmit{};
        UsbHostBackend backend() noexcept {
            return {this,
                [](void* c,const UsbHostConfig&) noexcept {
                    ++static_cast<MockUsbHost*>(c)->starts; return true;
                },
                [](void* c,std::uint64_t) noexcept {
                    auto& b=*static_cast<MockUsbHost*>(c); ++b.polls;
                    auto result=b.event; b.event={};
                    if (result.kind==UsbHostEventKind::Detached ||
                        (result.token.generation==b.token.generation &&
                         result.token.serial==b.token.serial &&
                         result.kind!=UsbHostEventKind::None &&
                         result.kind!=UsbHostEventKind::Ready)) b.pending=false;
                    return result;
                },
                [](void* c,UsbTransferToken token,std::uint8_t,std::uint64_t now) noexcept {
                    auto& b=*static_cast<MockUsbHost*>(c);
                    if (b.failSubmit || b.pending) return false;
                    b.token=token; b.submittedAt=now; b.pending=true; ++b.submits; return true;
                }};
        }
    };
    const UsbHostConfig hostConfig{0x1234,0x5678,3,0x81,64,1,4,10000,true};
    const UsbHostInterface hostInterface{0x1234,0x5678,3,0,3,0,0,0x81,3,1,64,true};
    if (argc==2 && std::strcmp(argv[1],"--usb-host")==0) {
        // 人工descriptor。音声などの別interfaceより後ろにあるHIDを明示選択。
        const std::array<std::uint8_t,34> descriptor{
            9,2,34,0,2,1,0,0x80,50,
            9,4,0,0,0,1,1,0,0,
            9,4,3,0,1,3,0,0,0,
            7,5,0x81,3,64,0,1};
        auto parsed=findDualSenseInterface(hostConfig,0x1234,0x5678,true,descriptor.data(),descriptor.size());
        assert(parsed && matchesDualSenseInterface(hostConfig,*parsed));
        auto relaxed=descriptor; relaxed[31]=48; relaxed[33]=4; // packetBytes>=reportLength, intervalMs>0
        auto relaxedParsed=findDualSenseInterface(hostConfig,0x1234,0x5678,true,relaxed.data(),relaxed.size());
        assert(relaxedParsed && matchesDualSenseInterface(hostConfig,*relaxedParsed));
        auto bad=descriptor; bad[18]=0;
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,true,bad.data(),bad.size()));
        bad=descriptor; bad[24]=1; // Boot subclass
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,true,bad.data(),bad.size()));
        bad=descriptor; bad[31]=65;
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,true,bad.data(),bad.size()));
        bad=descriptor; bad[29]=0x01;
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,true,bad.data(),bad.size()));
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,true,descriptor.data(),33));
        assert(!findDualSenseInterface(hostConfig,0x1234,0x9999,true,descriptor.data(),descriptor.size()));
        assert(!findDualSenseInterface(hostConfig,0x1234,0x5678,false,descriptor.data(),descriptor.size()));

        MockUsbHost mock;
        UsbHostPort port;
        auto unverified=hostConfig; unverified.verified=false;
        assert(!port.start(unverified,mock.backend()) && mock.starts==0);
        assert(port.start(hostConfig,mock.backend()) && mock.starts==1);
        // 列挙が終わらない期間にも毎回即時に戻り、報告を発行しない。
        for (std::uint64_t t=0;t<=400000;t+=2000) port.poll(t);
        assert(mock.polls==201 && !mock.submits && !port.takeReport());
        mock.event={UsbHostEventKind::Ready,1,402000,hostInterface};
        port.poll(402000);
        auto conn=port.takeConnectionEvent(); assert(conn && conn->connected && conn->generation==1);
        assert(!port.takeConnectionEvent());
        port.poll(402001); assert(mock.submits==1 && mock.token.generation==1 && mock.token.serial==1);
        auto first=mock.token;
        mock.event={UsbHostEventKind::Done,1,402010,{},first,4,{1,128,128,0}};
        port.poll(402020);
        auto report=port.takeReport();
        assert(report && report->receivedAtUs==402010 && report->length==4 && report->data[0]==1 &&
               report->token.serial==1 && report->sequence==1);
        assert(!port.takeReport());
        port.poll(402500); assert(mock.submits==1);
        port.poll(403001); assert(mock.submits==2);
        mock.event={UsbHostEventKind::Nak,1,403010,{},mock.token};
        port.poll(403020); report=port.takeReport();
        assert(!report && port.summary().naks==1 && port.summary().connected);
        port.poll(404001); assert(mock.submits==3);
        mock.event={UsbHostEventKind::Done,1,404010,{},first,4,{1,128,128,1}};
        port.poll(404020); assert(!port.takeReport() && port.summary().inFlight);
        mock.event={UsbHostEventKind::Done,1,404030,{},mock.token,65};
        port.poll(404040); report=port.takeReport();
        assert(report && report->length==0 && port.summary().invalidReports==1 &&
               report->token.serial==3 && report->sequence==2);
        port.poll(405001); assert(mock.submits==4);
        mock.event={UsbHostEventKind::Stall,1,405010,{},mock.token};
        port.poll(405020); conn=port.takeConnectionEvent();
        assert(conn && !conn->connected && conn->generation==1 && !port.takeReport());
        mock.event={UsbHostEventKind::Ready,1,406000,hostInterface};
        port.poll(406000); assert(!port.takeConnectionEvent());
        mock.event={UsbHostEventKind::Ready,2,407000,hostInterface};
        port.poll(407000); conn=port.takeConnectionEvent();
        assert(conn && conn->connected && conn->generation==2);
        port.poll(407001); assert(mock.submits==5 && mock.token.generation==2 && mock.token.serial==1);
        mock.event={UsbHostEventKind::Done,1,407010,{},first,4};
        port.poll(407020); assert(!port.takeReport() && port.summary().inFlight);
        assert(mock.submittedAt==407001);
        port.poll(mock.submittedAt+9999); assert(port.summary().inFlight);
        port.poll(mock.submittedAt+10000); conn=port.takeConnectionEvent();
        assert(conn && !conn->connected && !port.summary().inFlight);
        assert(port.summary().reports==1 && port.summary().faults==2);
        std::puts("PASS: USB HID descriptors, finite polling, generation/serial, NAK, stall, timeout");
        return 0;
    }
    if (argc==2 && std::strcmp(argv[1],"--usb-input")==0) {
        using namespace balancing;
        // 人工の4バイト形式。実DualSenseの配置を表さない。
        const DualSenseConfig cfg{{1,4,{1,10,128,240,true,2},{2,0,127,255,false,3},
                                     {3,1},{3,2},true},300000,1000000,200000};
        DualSenseHidCodec codec{cfg.hid};
        std::array<std::uint8_t,4> report{1,128,127,0};
        assert(codec.enabled() && codec.decode(report.data(),4)->speedMps==0);
        report[1]=10; report[2]=255;
        auto decoded=codec.decode(report.data(),4);
        assert(decoded && decoded->speedMps==2 && decoded->yawRadS==3);
        report[1]=9; assert(!codec.decode(report.data(),4));
        report={1,128,127,0};
        assert(!codec.decode(report.data(),3) && !codec.decode(nullptr,4));
        report[0]=2; assert(!codec.decode(report.data(),4)); report[0]=1;
        auto bad=cfg.hid; bad.circle=bad.options;
        assert(!DualSenseHidCodec{bad}.enabled());
        RemoteControlService remote{{300000,200000,2,3,0.01f,0.01f,10,10,true}};
        DualSenseService usb{remote,cfg};
        assert(usb.connect(1,0));
        std::uint64_t serial=0;
        const auto send=[&](std::uint64_t t,unsigned buttons) {
            report[3]=static_cast<std::uint8_t>(buttons);
            assert(usb.receive(1,++serial,report.data(),4,t,t));
            return usb.takeEvents(t);
        };
        // 接続前から押したままのOPTIONSでは、1秒以上経過しても発火しない。
        for (std::uint64_t t=100000;t<=1200000;t+=100000) assert(!send(t,1).arm);
        assert(!send(1300000,0).arm);
        for (std::uint64_t t=1400000;t<2400000;t+=100000) assert(!send(t,1).arm);
        assert(send(2400000,1).arm);
        assert(!send(2500000,1).arm);
        assert(!usb.receive(1,serial,report.data(),4,2600000,2600000));
        assert(!usb.takeEvents(2900000).arm);
        assert(send(3000000,0).arm==false);
        // 切替後はUSB ARM無効、停止ボタンだけは有効。
        assert(usb.selectSource(OperatorSource::CanRemote,RobotState::Disarmed,3000000));
        assert(!usb.selectSource(OperatorSource::UsbDualSense,RobotState::Balancing,3000000));
        for (std::uint64_t t=3100000;t<=4100000;t+=100000) assert(!send(t,1).arm);
        assert(!send(4200000,0).disarm);
        assert(!send(4300000,2).disarm); assert(!send(4400000,2).disarm);
        assert(send(4500000,2).disarm);
        assert(!send(4600000,2).disarm);
        assert(usb.disconnect(1,4700000));
        assert(!usb.receive(1,++serial,report.data(),4,4800000,4800000));
        assert(!usb.connect(1,4800000) && usb.connect(2,4800000));
        assert(!usb.receive(1,++serial,report.data(),4,4800100,4800100));
        // 転送欠落と不正報告で長押しを再開しない。
        report[3]=0; assert(usb.receive(2,1,report.data(),4,4900000,4900000));
        assert(usb.selectSource(OperatorSource::UsbDualSense,RobotState::Disarmed,4900000));
        assert(usb.receive(2,2,report.data(),4,5000000,5000000));
        report[3]=1;
        assert(usb.receive(2,3,report.data(),4,5100000,5100000));
        assert(usb.receive(2,5,report.data(),4,5200000,5200000));
        for (std::uint64_t i=6;i<18;++i) {
            auto at=5200000+(i-5)*100000;
            assert(usb.receive(2,i,report.data(),4,at,at));
            assert(!usb.takeEvents(at).arm);
        }
        assert(!usb.receive(2,18,report.data(),3,6500000,6500000));
        assert(!usb.takeEvents(6500000).arm);
        assert(remote.update(RobotState::Balancing,6500000)->waiting_neutral);
        std::puts("PASS: USB report validation, generation, continuous holds, source/stop priority");
        return 0;
    }
    if (argc==2 && std::strncmp(argv[1],"--drive-sil",11)==0) {
        using namespace balancing;
        using namespace balancing::protocol;
        const bool nonlinear=std::strncmp(argv[1],"--drive-sil-nonlinear",21)==0;
        const bool nonlinearGas=std::strcmp(argv[1],"--drive-sil-nonlinear-gas")==0;
        const bool nonlinearTx=std::strcmp(argv[1],"--drive-sil-nonlinear-tx")==0;
        const bool nonlinearRx=std::strcmp(argv[1],"--drive-sil-nonlinear-rx")==0;
        nonlinear_can::Peer peer(nonlinearGas);
        if(nonlinear) nonlinearPeer=&peer;
        const bool bridgeMode=std::strcmp(argv[1],"--drive-sil-vcan-bridge")==0;
        const bool threePeer=bridgeMode || std::strcmp(argv[1],"--drive-sil-three-peer")==0;
        const bool usbHostMode=std::strcmp(argv[1],"--drive-sil-usb-host")==0;
        const bool usbMode=std::strcmp(argv[1],"--drive-sil-usb")==0 || usbHostMode;
        const bool shortDeadline=std::strcmp(argv[1],"--drive-sil-short-deadline")==0;
        const bool longDeadline=std::strcmp(argv[1],"--drive-sil-long-deadline")==0;
        const bool timeout=std::strcmp(argv[1],"--drive-sil-timeout")==0 || shortDeadline || longDeadline;
        const bool stale=std::strcmp(argv[1],"--drive-sil-stale")==0;
        const bool rsTimeout=std::strcmp(argv[1],"--drive-sil-rs-timeout")==0;
        const bool txError=std::strcmp(argv[1],"--drive-sil-tx-error")==0;
        const bool composeError=std::strcmp(argv[1],"--drive-sil-compose-error")==0;
        const bool physicalUnverified=std::strcmp(argv[1],"--drive-sil-physical-unverified")==0;
        const bool physicalNoWatchdog=std::strcmp(argv[1],"--drive-sil-physical-no-watchdog")==0;
        const bool physical=std::strcmp(argv[1],"--drive-sil-physical")==0 || physicalUnverified || physicalNoWatchdog;
        const bool estop=std::strcmp(argv[1],"--drive-sil-estop")==0;
        const bool invalid=std::strcmp(argv[1],"--drive-sil-invalid")==0;
        const bool invalidRsDeadline=std::strcmp(argv[1],"--drive-sil-invalid-rs-deadline")==0;
        const bool invalidWheelDeadline=std::strcmp(argv[1],"--drive-sil-invalid-wheel-deadline")==0;
        const bool invalidModel=std::strcmp(argv[1],"--drive-sil-invalid-model")==0;
        const bool rxLoss=std::strcmp(argv[1],"--drive-sil-rx-loss")==0;
        const bool imuExpiry=std::strcmp(argv[1],"--drive-sil-imu-expiry")==0;
        const bool powerExpiry=std::strcmp(argv[1],"--drive-sil-power-expiry")==0;
        const bool gap=std::strcmp(argv[1],"--drive-sil-gap")==0;
        const bool reference=std::strcmp(argv[1],"--drive-sil-wheel-reference")==0;
        const bool referenceActive=std::strcmp(argv[1],"--drive-sil-wheel-reference-active")==0;
        const bool referenceDisabled=std::strcmp(argv[1],"--drive-sil-wheel-reference-disabled")==0;
        std::array<DiagnosticSlot,4> faults{};
        DriveSilProfile p{};
        // これらは人工fixture。現物のCADやゲイン、送信期限、モータIDではない。
        p.communication.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        p.communication.operatorConfig={10000,2000,2,3,0.01f,0.01f,10,10,true};
        // HTTPの独立サンプルを仮想時刻で配送するfixture。実機期限ではない。
        if (bridgeMode) p.communication.operatorConfig.input_timeout_us=100000;
        p.communication.faultSlots=faults.data(); p.communication.faultCapacity=faults.size();
        if (usbMode) p.communication.usb={{1,4,{1,0,128,255,false,2},{2,0,128,255,false,3},
                                          {3,1},{3,2},true},10000,4000,2000};
        for (auto& leg:p.estimator.legs) {
            leg.motor={{0,0},{0,0},{1,1},1,1,true};
            leg.fixture={0.2f,0.15f,0.15f,0.25f,0.25f,0.02f,0.01f,-1};
        }
        p.estimator.wheels={{{0.1f,10,1,true},{0.1f,10,-1,true}}};
        p.controller.lqr.verified=true;
        p.controller.lqr.max_position_error_m=0.2f;
        p.controller.lqr.gain[LqrWheelTotal][LqrPitch]=2;
        p.controller.lqr.gain[LqrWheelTotal][LqrPosition]=1;
        p.controller.lqr.gain[LqrHipTotal][LqrPitch]=3;
        p.controller.legPd={100,10,2,0.5f,4,true};
        p.controller.yawPi={3,4,2,true};
        p.controller.wheelTorqueLimitNm={5,5};
        for (auto& a:p.converter.rs06) a={1.5f,1,4,true};
        for (auto& a:p.converter.c620) a={0.4f,1,4,true};
        if(nonlinear){
            for(unsigned side=0;side<2;++side){
                const float dir=side?-1.f:1.f;
                auto& l=p.estimator.legs[side];
                l.motor={{.1f,-.2f},{0,0},{dir,dir},16,24,true};
                l.model=LegGeometryModel::CadSixbarCandidate;
                p.estimator.wheels[side]={float(nonlinear_can::canPlant.radius),float(nonlinear_can::ratio),dir,true};
                p.converter.c620[side]={.5f,dir,6,true};
                for(unsigned i=0;i<2;++i)p.converter.rs06[2*side+i]={1.5f,dir,12,true};
            }
            for(unsigned i=0;i<2;++i)for(unsigned j=0;j<6;++j)p.controller.lqr.gain[i][j]=nonlinear_can::canGain[6*i+j];
            p.controller.lqr.equilibrium_theta_rad=nonlinear_can::canGain[12];
            p.controller.legPd={800,40,0,0,float(nonlinear_can::canPlant.supportEach),true};
            p.controller.yawPi={0,0,0,true};
            p.controller.wheelTorqueLimitNm={3,3};
            p.controller.gasCylinder={nonlinearGas,nonlinearGas,nonlinear_can::assist};
        }
        if (invalid) p.converter.c620[1].verified=false;
        if (invalidModel) p.controller.lqr.verified=false;
        p.arm={50000,true}; p.interlocks={true,true,true,true,true,true,MechanismSafety::Safe};
        // 旧Cモデルの注入期限試験を実際のC++送信経路へ移す。
        // 人工値であり本番の送信期限を決めない。
        p.tx={12000,shortDeadline?4000u:(longDeadline?10000u:6000u)};
        if (invalidRsDeadline) p.tx.rs06TxTimeoutUs=0;
        if (invalidWheelDeadline) p.tx.c620TxTimeoutUs=0;
        p.communication.allowWheelReferenceReset=reference || referenceActive;
        assert(!resetApplicationWheelReference());
        if (composeError) p.failCompositionAfterDriveFrames=6;
        if (physical) {
            // 実機用の結合経路を模擬レジスタだけで通す。製品固定設定は変更しない。
            F446RuntimeConfig board{};
            board.application=p.communication;
            board.selfDefinedCan2=true;
            board.motors.rs06={{11,12,13,14},0x5a};
            board.motors.rs06MappingVerified=true;
            board.motors.wheelContinuity={{{4000,true},{4000,true}}};
            board.motors.stopOutput={true,true};
            board.imu.port={5000,true};
            board.imu.sensor={30000,10000,true};
            board.imu.filter.verified=true;
            board.imu.calibration={nullptr,nullptr,20000,true};
            board.watchdog.enabled=board.watchdog.verified=true;
            board.output={true,true,12000,6000};
            board.drive={p.estimator,p.arm,p.controller,p.converter,ControlDomain::Physical};
            for(auto& leg:board.drive.estimator.legs) {
                leg.model=LegGeometryModel::CadSixbarCandidate;
                leg.geometryVerified=true;
                // 模擬の静止角を六節モデルの正差角分岐に写す。
                leg.motor={{-1.57079632679f,-1.57079632679f},{.8f,-.8f},{1,1},1,1,true};
            }
            board.drive.estimator.jointRanges=std::array<JointRange,4>{{{-2,2,true},{-2,2,true},{-2,2,true},{-2,2,true}}};
            board.drive.estimator.mechanism={{.25f,.25f,.25f,.25f},{1,1,1,1},2000,true};
            board.drive.estimator.attitude.verified=true;
            for(auto& a:board.drive.converter.rs06) a.motorRevsPerJointRev=1;
            board.drive.converter.c620[1].currentDirection=-1;
            board.drive.controller.wheelTorqueLimitNm={1.5f,1.5f};
            assert(validPhysicalDriveConfiguration(board));
            assert(!validPhysicalDriveConfiguration(productionRuntimeConfig));
            auto invalidBoard=board;invalidBoard.output.verified=false;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.drive.estimator.mechanism.verified=false;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.drive.estimator.attitude.verified=false;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.drive.estimator.legs[0].geometryVerified=false;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.output.c620TxTimeoutUs=0;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.watchdog.verified=false;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.drive.converter.c620[1].currentDirection=1;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            invalidBoard=board;invalidBoard.application.communication.tokenOrigin=0xD000u;
            assert(!validPhysicalDriveConfiguration(invalidBoard));
            if(physicalUnverified) board.output.verified=false;
            p.physicalProfile=board;
            p.interlocks.mechanism=MechanismSafety::Unverified;
        }
        assert(initializeDriveSil(p));
        if(physical && !physicalNoWatchdog) assert(bindApplicationWatchdog({nullptr,[](void*) noexcept{return true;},true}));
        assert(!resetApplicationWheelReference());
        expectSelfDefinedCan2=true;
        silImu=true;
        MotorObservationConfig mc{{{11,12,13,14},0x5a},true,{{{4000,true},{4000,true}}}};
        if(physical) mc=p.physicalProfile->motors;
        assert(startCanObservation(&handle,&handle2,mc,true));
        if(physical) assert(drive_runtime::physicalDriveBound()==!physicalUnverified);
        const auto rx=[&](const CanFrame& f) {
            std::uint32_t low=0,high=0;
            for (unsigned i=0;i<4;++i) {
                low|=std::uint32_t{f.data[i]}<<(8*i);
                high|=std::uint32_t{f.data[i+4]}<<(8*i);
            }
            can2.sFIFOMailBox[0]={(f.id<<3u)|CAN_RI0R_IDE,f.dlc,low,high};
            can2.RF0R.count=1;
            assert(balancing_f446_can2_capture_irq());
        };
        const auto request=[&](RemoteRequestKind kind,std::uint16_t id,
                               std::optional<WireInputSource> source=std::nullopt) {
            rx(*encodeRemoteRequest({kind,id,source}));
        };
        bool suppressPower=false;
        bool periodicRsReports=false;
        const auto feedback=[&](bool running,unsigned wheel=1000) {
            if(nonlinear){
                auto inject=[&](CAN_TypeDef& bus,const CanFrame& f){
                    std::uint32_t lo=0,hi=0;
                    for(unsigned j=0;j<4;++j){lo|=std::uint32_t(f.data[j])<<(8*j);hi|=std::uint32_t(f.data[j+4])<<(8*j);}
                    bus.sFIFOMailBox[0]={f.extended?(f.id<<3)|CAN_RI0R_IDE:f.id<<21,f.dlc,lo,hi};
                    bus.RF0R.count=1;
                    assert((&bus==CAN1?balancing_f446_can1_capture_irq():balancing_f446_can2_capture_irq()));
                };
                for(unsigned axis=0;axis<4;++axis)inject(can1,peer.legReport(axis));
                for(unsigned side=0;side<2;++side)inject(can2,peer.wheelReport(side));
                if(!suppressPower)rx(*encodePowerStatus({WirePowerState::On,0,0,1}));
                return;
            }
            // Type2角度=-pi/2付近、速度・トルク中心。4軸の新規報告をIRQ経由で供給。
            for (unsigned id=11;id<=14;++id) {
                const auto rawId=((periodicRsReports?24u:2u)<<24u)|((running?2u:0u)<<22u)|(id<<8u)|0x5au;
                can1.sFIFOMailBox[0]={(rawId<<3u)|CAN_RI0R_IDE,8u,0x0080ff6fu,0x2c010080u};
                can1.RF0R.count=1;
                assert(balancing_f446_can1_capture_irq());
            }
            pushWheel(0x201,8,wheel); assert(balancing_f446_can2_capture_irq());
            pushWheel(0x202,8,1000); assert(balancing_f446_can2_capture_irq());
            if (!suppressPower) rx(*encodePowerStatus({WirePowerState::On,0,0,1}));
        };
        const auto pre=[&](std::uint64_t at,bool running,unsigned wheel=1000) {
            DWT->CYCCNT=static_cast<std::uint32_t>((at-20)*168u);
            feedback(running,wheel);
        };
        const auto tick=[&](std::uint64_t at) {
            DWT->CYCCNT=static_cast<std::uint32_t>(at*168u);
            if(physical) balancing_app_begin_control_tick(static_cast<std::uint32_t>(at/2000));
            balancing_f446_can_service();
            balancing_app_control_tick();
            assert(driveSilObservation());
            return *driveSilObservation();
        };
        struct Counts { unsigned stop{},enable{},torque{},zero{},current{},diagnostic{}; };
        auto classify=[](CAN_TypeDef& bus,unsigned i,Counts& c) {
            const auto& m=bus.sTxMailBox[i];
            if (&bus==CAN1) {
                const auto type=(m.TIR>>27u)&31u;
                if (type==4) ++c.stop;
                else if (type==3) ++c.enable;
                else { assert(type==1); ++c.torque; }
            } else if ((m.TIR&CAN_TI0R_IDE)==0) {
                assert((m.TIR>>21u)==0x200u && m.TDHR==0);
                if (m.TDLR==0) ++c.zero; else ++c.current;
            } else ++c.diagnostic;
        };
        // 3機器SILだけがF446の実送信メールボックスからPiへフレームを配送する。
        // 人工応答を作らず、他の既存試験の終端処理は維持する。
        std::optional<pi::PeerState> piPeer;
        std::optional<pi::MatchedResponse> matched;
        std::uint64_t peerStamp{};
        const auto deliverPi=[&](const CanFrame& f,std::uint64_t at) {
            if (bridgeMode) {
                // ホスト専用のテキスト境界。CANソケットやデバイスを直接開かない。
                std::printf("F %08x %u",static_cast<unsigned>(f.id),static_cast<unsigned>(f.dlc));
                for (unsigned i=0;i<f.dlc;++i) std::printf(" %02x",static_cast<unsigned>(f.data[i]));
                std::puts("");
                return;
            }
            if (!piPeer) return;
            const auto incoming=pi::decodeIncoming(f,false,false);
            if (!incoming) return;
            if (std::holds_alternative<PowerStatusPayload>(*incoming) ||
                std::holds_alternative<RobotStatusPayload>(*incoming))
                (void)piPeer->acceptStatus(*incoming,at,at);
            else if (auto reply=piPeer->acceptResponse(*incoming,at,at)) {
                assert(!matched);
                matched=reply;
                // ROS操作ノードと同様、照合後に旧状態報告を失効させる。
                piPeer->invalidate(at);
            } else if (std::holds_alternative<NodeId>(*incoming)) piPeer->invalidate(at);
        };
        const auto drain=[&](bool holdWheel=false,bool holdTorque=false) {
            Counts counts{};
            // 受付→物理送信完了を区別し、空きができた後の第4軸も回収。
            for (unsigned round=0;round<8;++round) {
                bool any=false;
                for (auto* bus:{CAN1,CAN2}) for (unsigned i=0;i<3;++i) {
                    auto& m=bus->sTxMailBox[i];
                    if (!(m.TIR&CAN_TI0R_TXRQ)) continue;
                    bus->TSR.bits &= ~(CAN_TSR_TME0<<i);
                    if (holdWheel && bus==CAN2 && !(m.TIR&CAN_TI0R_IDE)) continue;
                    if (holdTorque && bus==CAN1 && ((m.TIR>>27u)&31u)==1) continue;
                    classify(*bus,i,counts);
                    if(nonlinear && (bus==CAN1 || !(m.TIR&CAN_TI0R_IDE))){
                        CanFrame f{bus==CAN1?m.TIR>>3:m.TIR>>21,{},static_cast<std::uint8_t>(m.TDTR&15u),bus==CAN1};
                        for(unsigned j=0;j<4;++j){f.data[j]=std::uint8_t(m.TDLR>>(8*j));f.data[j+4]=std::uint8_t(m.TDHR>>(8*j));}
                        peer.delivered(f);
                    }
                    if ((piPeer || bridgeMode) && bus==CAN2 && (m.TIR&CAN_TI0R_IDE)) {
                        CanFrame frame{m.TIR>>3u,{},static_cast<std::uint8_t>(m.TDTR&15u),true};
                        for (unsigned j=0;j<4;++j) {
                            frame.data[j]=static_cast<std::uint8_t>(m.TDLR>>(8*j));
                            frame.data[j+4]=static_cast<std::uint8_t>(m.TDHR>>(8*j));
                        }
                        deliverPi(frame,++peerStamp);
                    }
                    any=true;
                    m.TIR &= ~CAN_TI0R_TXRQ;
                    bus->TSR.bits |= (CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|CAN_TSR_TXOK0)<<(8*i));
                }
                if (!any) break;
                DWT->CYCCNT+=168u;
                assert(balancing_f446_can1_capture_irq()); assert(balancing_f446_can2_capture_irq());
                const auto generation=balancing::motorObservation()->generation;
                balancing_f446_can_poll(); balancing_app_poll();
                // 第4軸の送出は500Hzの観測世代を進めずに進行する。
                assert(balancing::motorObservation()->generation==generation);
            }
            return counts;
        };
        if (threePeer) {
            namespace f303=balancing::power;
            // 既存F303論理SILと同じ人工設定。実機パラメータは一切変更しない。
            constexpr f303::ApplicationConfig powerConfig{
                {true,1.0F,2000,10000,3000,3000,1000,5000},
                {true,{0,4095,0.125F,0},{0,4095,0.125F,0},{0,4095,0.25F,-10},
                 40,52,40,54,10,2000,3000},
                f303::ResetCause::BatteryConnection,true};
            struct Outputs { bool pre{},main{}; } outputs;
            f303::Application power{powerConfig};
            f303::PowerCanRx powerRx{};
            f303::CycleResult powerResult{};
            if (!bridgeMode) piPeer.emplace(pi::PeerTiming{500000,500000});
            pi::MotionCandidate motion{{100000,1,2},0};
            suppressPower=true; // 既存の人工ON報告を完全に無効化。
            std::uint64_t at=0;
            std::uint16_t nextId=1;
            std::optional<CanFrame> remoteRx;
            bool running=false;
            const auto apply=[](void* ctx,const f303::BoardOutput& o) noexcept {
                auto& v=*static_cast<Outputs*>(ctx);
                v.pre=o.prechargeOn; v.main=o.mainOn;
                return true;
            };
            const auto send=[&](const CanFrame& f) {
                if (decodePowerRequest(f) || decodeEmergencyStop(f)) {
                    assert(powerRx.count<powerRx.capacity);
                    powerRx.frames[powerRx.count++]=f;
                }
                if (decodeRemoteRequest(f) || decodeMotionCommand(f) || decodeEmergencyStop(f)) {
                    assert(!remoteRx);
                    remoteRx=f;
                }
            };
            // F303は1ms、F446は2ms。F303の実送信候補をF446の実受信IRQへ渡す。
            const auto advance=[&] {
                at+=2000;
                for (const auto t:{at-1020,at-20}) {
                    DWT->CYCCNT=static_cast<std::uint32_t>(t*168u);
                    f303::CycleInput in{};
                    in.pendingTicks=1; in.nowUs=t;
                    in.adc={true,384,static_cast<std::uint16_t>(outputs.pre||outputs.main?376:0),40,t};
                    in.estopOk=true; in.hardwareFault=false; in.shutdownPending=false;
                    in.rx=powerRx; powerRx={};
                    powerResult=power.runCycle(in,apply,&outputs);
                    assert(powerResult.completed);
                    if (powerResult.tx.emergency) {
                        rx(powerResult.tx.emergency->frame());
                        deliverPi(powerResult.tx.emergency->frame(),t);
                    }
                    if (powerResult.tx.status) {
                        rx(powerResult.tx.status->frame());
                        deliverPi(powerResult.tx.status->frame(),t);
                    }
                    for (std::size_t i=0;i<powerResult.tx.replyCount;++i)
                        deliverPi(powerResult.tx.replies[i].frame(),t+1);
                }
                pre(at,running);
                if (remoteRx) { rx(*remoteRx); remoteRx.reset(); }
                const auto result=tick(at);
                peerStamp=at;
                const auto counts=drain();
                if (result.control.sequence.state!=RobotState::Balancing)
                    assert(counts.torque==0 && counts.current==0);
                return std::make_pair(result,counts);
            };
            if (bridgeMode) {
                // 1行のTは入力なし、Rは新規CANフレーム1件を伴う2msステップ。
                // RS06模型は送信完了した有効化・停止を見て次周期の報告を変える。
                // すべての応答と状態は上の実Application/メールボックスから取得。
                unsigned enabled=0,stopped=0;
                char command{};
                while (std::scanf(" %c",&command)==1) {
                    if (command=='R') {
                        unsigned id{},dlc{};
                        assert(std::scanf("%x %u",&id,&dlc)==2 && id<=0x1fffffffu && dlc<=8);
                        CanFrame frame{id,{},static_cast<std::uint8_t>(dlc),true};
                        for (unsigned i=0;i<dlc;++i) {
                            unsigned byte{};
                            assert(std::scanf("%x",&byte)==1 && byte<=255);
                            frame.data[i]=static_cast<std::uint8_t>(byte);
                        }
                        assert(decodePowerRequest(frame) || decodeRemoteRequest(frame) ||
                               decodeMotionCommand(frame) || decodeEmergencyStop(frame));
                        send(frame);
                    } else assert(command=='T');
                    const auto [result,counts]=advance();
                    if (counts.stop) {
                        enabled=0;stopped+=counts.stop;
                        if (stopped>=4) {running=false;stopped=0;}
                    }
                    if (counts.enable) {
                        stopped=0;enabled+=counts.enable;
                        if (enabled>=4) {running=true;enabled=0;}
                    }
                    const auto obs=applicationObservation();
                    const auto target=obs->operatorTarget.value_or(OperatorTarget{});
                    std::printf("S %llu %u %u %u %u %u %u %u %u %u %u %.8g %.8g\n",
                        static_cast<unsigned long long>(at),
                        static_cast<unsigned>(powerResult.power.state),
                        static_cast<unsigned>(result.control.sequence.state),
                        static_cast<unsigned>(outputs.pre),static_cast<unsigned>(outputs.main),
                        static_cast<unsigned>(target.operator_ready),counts.stop,counts.enable,
                        counts.torque,counts.zero,counts.current,
                        static_cast<double>(target.speed_m_s),static_cast<double>(target.yaw_rate_rad_s));
                    std::fflush(stdout);
                }
                return 0;
            }
            const auto wait=[&](auto condition) {
                for (unsigned i=0;i<300 && !condition();++i) advance();
                assert(condition());
            };
            const auto state=[&] { return piPeer->snapshot(at+100); };
            const auto fresh=[&] { const auto s=state(); return s.powerFresh&&s.robotFresh; };
            const auto operate=[&](pi::Operation op,std::uint8_t source=0) {
                const auto reason=pi::operationRejection(op,source,state());
                if (reason) std::fprintf(stderr,"operation %u at %llu rejected: %s\n",static_cast<unsigned>(op),static_cast<unsigned long long>(at),reason);
                assert(!reason);
                const auto f=pi::operationFrame(op,source,nextId++);
                assert(f);
                matched.reset();
                // 停止時の旧照合破棄・全操作の速度境界はROSノードと同じ順序。
                if (pi::isStopOperation(op)) piPeer->invalidate(at+99);
                motion.invalidate(at+100);
                assert(piPeer->trackSubmitted(*f,at+100));
                send(*f);
            };
            const auto reply=[&](ResultCode expected) {
                wait([&]{return matched.has_value();});
                const auto actual=std::visit([](const auto& r){return r.result;},*matched);
                if (actual!=expected) std::fprintf(stderr,"reply at %llu: expected %u actual %u\n",static_cast<unsigned long long>(at),static_cast<unsigned>(expected),static_cast<unsigned>(actual));
                assert(actual==expected);
                matched.reset();
            };
            const auto velocity=[&](double speed,double yaw) {
                const auto f=motion.accept({at+101,speed,yaw},piPeer->snapshot(at+101),at+101);
                assert(f); send(*f);
            };
            // 通常電池接続のfixtureを、最初の明示OFFで停止状態にする。
            // 異常リセットのFAULTからの解除は別の安全条件を要する。
            operate(pi::Operation::PowerOff);
            advance();
            reply(ResultCode::AlreadyInState);
            wait(fresh);
            assert(state().power->value.state==WirePowerState::Off);
            assert(pi::operationRejection(pi::Operation::Arm,0,state()));
            operate(pi::Operation::PowerOn);
            reply(ResultCode::Accepted);
            assert(!state().powerFresh && !state().robotFresh);
            wait([&]{return fresh()&&state().power->value.state==WirePowerState::On;});
            assert(outputs.main&&!outputs.pre);
            operate(pi::Operation::SelectSource,1);
            reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().robot->value.source==WireInputSource::CanRemote;});
            // Piの中立CAN候補がF446側で成立してからARMする。
            velocity(0,0); advance();
            velocity(0,0); advance();
            assert(applicationObservation()->operatorTarget->operator_ready);
            operate(pi::Operation::Arm);
            auto res=advance();
            assert(res.first.control.sequence.state==RobotState::Arming);
            assert(res.second.enable==3);
            running=true;
            reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Balancing;});
            // 状態報告待ちの間に中立期限が切れるため、新規中立から復帰。
            velocity(0,0); advance();
            velocity(0,0); advance();
            unsigned currents=0,torques=0;
            for (unsigned i=0;i<6;++i) {
                velocity(.3,.1);
                res=advance();
                assert(res.first.control.sequence.state==RobotState::Balancing);
                assert(res.first.control.appliedReference->forwardVelocityMps>0);
                assert(res.first.frames && res.first.frames->fixtureOnly);
                currents+=res.second.current; torques+=res.second.torque;
            }
            assert(currents==6&&torques==12);
            std::puts("PASS three-peer SIL: real power ON, source, neutral, ARM and 250/500Hz motor output");
            operate(pi::Operation::Disarm);
            res=advance();
            assert(res.first.control.sequence.state==RobotState::Disarmed&&res.first.outputInhibited);
            assert(res.second.stop==4&&res.second.zero==1);
            reply(ResultCode::Accepted);
            running=false;
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Disarmed;});
            velocity(0,0); advance(); velocity(0,0); advance();
            operate(pi::Operation::Arm);
            advance(); running=true; reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Balancing;});
            operate(pi::Operation::PowerOff);
            res=advance();
            assert(!outputs.main&&!outputs.pre&&res.first.control.sequence.state==RobotState::Fault);
            assert(res.second.current==0&&res.second.torque==0&&res.second.zero==1);
            reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().power->value.state==WirePowerState::Off&&
                            state().robot->value.state==WireRobotState::Fault;});
            assert(!motion.accept({at+101,.3,.1},state(),at+101));
            assert(pi::operationRejection(pi::Operation::Arm,0,state()));
            // 実F303/F446双方へ同一ESTOPを配送。再投入・再ARMなし。
            operate(pi::Operation::EmergencyStop);
            res=advance();
            assert(!outputs.main&&!outputs.pre&&powerResult.power.state==f303::PowerState::Fault);
            assert(res.first.control.sequence.state==RobotState::Fault&&res.second.current==0);
            // 電源を再投入しても自動復帰しない。RS06は故意にRunning報告を続ける。
            wait([&]{return fresh()&&state().power->value.state==WirePowerState::Fault;});
            operate(pi::Operation::PowerOn);
            reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().power->value.state==WirePowerState::On&&
                            state().robot->value.state==WireRobotState::Fault;});
            assert(outputs.main&&!outputs.pre);
            operate(pi::Operation::ClearFault);
            reply(ResultCode::SafetyRejected);
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Fault;});
            assert(pi::operationRejection(pi::Operation::Arm,0,state()));
            assert(!motion.accept({at+101,.3,.1},state(),at+101));
            // 停止後の新規Reset報告が戻っても、先ほどの拒否要求は再実行しない。
            running=false;
            for (unsigned i=0;i<4;++i) {
                res=advance();
                assert(res.first.control.sequence.state==RobotState::Fault);
            }
            // Type2確認後にType24だけで500ms維持してから明示解除する。
            periodicRsReports=true;
            for (unsigned i=0;i<250;++i) {
                res=advance();
                assert(res.first.control.sequence.state==RobotState::Fault);
            }
            operate(pi::Operation::ClearFault);
            res=advance();
            periodicRsReports=false;
            assert(res.first.control.sequence.state==RobotState::Disarmed &&
                   res.first.outputInhibited && res.second.current==0 && res.second.torque==0);
            reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Disarmed;});
            assert(state().robot->value.faultBits==0);
            assert(!motion.accept({at+101,.3,.1},state(),at+101));
            // 拒否済みstampは消費されるため、次周期の新規中立で復帰する。
            // 解除だけではARMしない。別の明示ARMで初めて運転可能。
            advance();
            velocity(0,0); advance(); velocity(0,0); advance();
            operate(pi::Operation::Arm);
            res=advance();
            assert(res.first.control.sequence.state==RobotState::Arming);
            running=true; reply(ResultCode::Accepted);
            wait([&]{return fresh()&&state().robot->value.state==WireRobotState::Balancing;});
            // 最後に再度両基板を停止。
            operate(pi::Operation::EmergencyStop);
            res=advance();
            assert(!outputs.main&&!outputs.pre&&res.first.control.sequence.state==RobotState::Fault);
            std::puts("PASS three-peer SIL: guarded CLEAR_FAULT rejection, explicit recovery and separate ARM");
            return 0;
        }
        if (reference || referenceDisabled) {
            // Normal position accumulation before the explicit operation.
            pre(2000,false);tick(2000);drain();
            pre(4000,false,1200);auto res=tick(4000);drain();
            assert(res.control.estimate && res.control.estimate->wheels[0].motion.positionM>0);
            auto old=*motorObservation();
            const auto generation=old.motors.c620[0].generation;
            DWT->CYCCNT=4100u*168u;
            if (referenceDisabled) {
                assert(!resetApplicationWheelReference());
                assert(motorObservation()->motors.c620[0].generation==generation);
                return 0;
            }
            // Hardware bus-off not yet delivered by IRQ must reject without clearing it.
            can2.ESR=CAN_ESR_BOFF;
            assert(!resetApplicationWheelReference() && can2.ESR==CAN_ESR_BOFF);
            can2.ESR=0;
            // Both hardware FIFO and captured IRQ queue must be empty; rejection
            // must preserve the queued frame, old generation and current estimate.
            pushWheel(0x201,8,1300);
            assert(!resetApplicationWheelReference());
            assert(can2.RF0R.count==1);
            assert(balancing_f446_can2_capture_irq());
            assert(!resetApplicationWheelReference());
            balancing_f446_can_service();
            assert(motorObservation()->motors.c620[0].latest->report.encoderRaw==1300);
            // A loss is retained by the motor even when newer frames arrive.
            can2.RF0R.flags=CAN_RF0R_FOVR0;
            assert(!resetApplicationWheelReference());
            assert(balancing_f446_can2_capture_irq());
            assert(!resetApplicationWheelReference());
            balancing_f446_can_service();
            assert(!motorObservation()->motors.c620[0].position);
            assert(!motorObservation()->motors.c620[1].position);
            // A scheduled cycle is not an operation boundary.
            DWT->CYCCNT=4200u*168u;
            balancing_app_begin_control_tick(1);
            assert(!resetApplicationWheelReference());
            balancing_f446_can_service();balancing_app_control_tick();drain();
            // The same operation succeeds only after the cycle and all TX terminals.
            DWT->CYCCNT=4300u*168u;
            assert(resetApplicationWheelReference());
            assert(!motorObservation() && !applicationObservation()->motors &&
                   !applicationObservation()->cycle && !driveSilObservation());
            assert(!resetApplicationWheelReference()); // same timestamp
            pushWheel(0x201,8,8000);assert(balancing_f446_can2_capture_irq());
            balancing_f446_can_service();
            assert(!motorObservation()->motors.c620[0].latest);
            assert(motorObservation()->motors.c620[0].generation==generation+1);
            DWT->CYCCNT=4400u*168u;
            pushWheel(0x201,8,1400);assert(balancing_f446_can2_capture_irq());
            balancing_f446_can_service();
            assert(motorObservation()->motors.c620[0].position->counts==0);
            assert(!motorObservation()->motors.c620[1].position);
            // Only when both fresh reports arrive can the estimate be reconstructed.
            pre(6000,false,1400);res=tick(6000);drain();
            assert(res.control.estimate && res.control.estimate->chassis.positionM==0);
            assert(motorObservation()->motors.c620[1].generation==generation+1);
            pre(8000,false,1600);res=tick(8000);drain();
            assert(res.control.estimate && res.control.estimate->wheels[0].motion.positionM>0);
            DWT->CYCCNT=8100u*168u;
            assert(resetApplicationWheelReference());
            pre(10000,false,1700);res=tick(10000);drain();
            assert(res.control.estimate && res.control.estimate->chassis.positionM==0);
            assert(motorObservation()->motors.c620[0].generation==generation+2);
            // A delivered but unconsumed E-STOP cannot be bypassed by a reset.
            DWT->CYCCNT=10100u*168u;
            rx(CanFrame{0x0004fc01u,{},0,true});
            balancing_f446_can_service();
            assert(!resetApplicationWheelReference());
            pre(12000,false);res=tick(12000);drain();
            assert(res.control.sequence.state==RobotState::Fault);
            DWT->CYCCNT=12100u*168u;
            assert(!resetApplicationWheelReference());
            std::puts("PASS: coordinated wheel reference reset, FIFO/IRQ boundaries, generation and fault");
            return 0;
        }
        if (usbMode) {
            auto* usb=applicationDualSense();
            assert(usb);
            MockUsbHost host;
            if (usbHostMode) {
                assert(startApplicationUsbHost(hostConfig,host.backend()));
                host.event={UsbHostEventKind::Ready,1,0,hostInterface};
                balancing_app_poll();
                assert(applicationObservation()->usbHost.connected);
            } else assert(usb->connect(1,0));
            std::uint64_t serial=0;
            std::uint64_t attachment=1;
            const auto deliver=[&](std::uint64_t at,const std::array<std::uint8_t,4>& d) {
                if (!usbHostMode) {
                    assert(usb->receive(attachment,++serial,d.data(),d.size(),at,at));
                    return;
                }
                balancing_app_poll(); // 必要なら新しい受信を一件だけ受付
                assert(host.pending);
                host.event={UsbHostEventKind::Done,attachment,at,{},host.token,d.size()};
                for (std::size_t i=0;i<d.size();++i) host.event.data[i]=d[i];
                balancing_app_poll(); // 完了配送
                assert(applicationObservation()->usbHost.connected && !host.pending);
            };
            // 有効な報告の間に通常NAKを挿入。実転送連番は進むがHID連続性は壊さない。
            const auto nak=[&](std::uint64_t at) {
                if (!usbHostMode) return;
                DWT->CYCCNT=static_cast<std::uint32_t>(at*168u);
                balancing_app_poll();
                assert(host.pending);
                host.event={UsbHostEventKind::Nak,attachment,at+10,{},host.token};
                DWT->CYCCNT=static_cast<std::uint32_t>((at+10)*168u);
                balancing_app_poll();
                assert(applicationObservation()->usbHost.connected && !host.pending);
            };
            auto report=[&](std::uint64_t at,unsigned buttons,unsigned speed=128) {
                std::array<std::uint8_t,4> d{1,static_cast<std::uint8_t>(speed),128,static_cast<std::uint8_t>(buttons)};
                deliver(at-20,d);
            };
            pre(2000,false); report(2000,0); auto res=tick(2000); drain();
            pre(4000,false); report(4000,0); res=tick(4000); drain();
            // PiのARMはUSB選択中には通らない。
            pre(6000,false); report(6000,1); request(RemoteRequestKind::Arm,1);
            res=tick(6000); assert(res.control.sequence.state==RobotState::Disarmed); drain();
            nak(6980);
            pre(8000,false); report(8000,1); res=tick(8000); assert(res.control.sequence.state==RobotState::Disarmed); drain();
            pre(10000,false); report(10000,1); res=tick(10000);
            assert(res.control.sequence.state==RobotState::Arming); drain();
            pre(12000,true); report(12000,0); res=tick(12000); drain();
            pre(14000,true); report(14000,0); res=tick(14000); drain();
            assert(res.control.sequence.state==RobotState::Balancing);
            pre(16000,true); report(16000,0,150); res=tick(16000); drain();
            assert(res.control.appliedReference->forwardVelocityMps>0);
            // USB切断はDISARMではなく、既存操作目標の減速を使う。
            if (usbHostMode) {
                DWT->CYCCNT=17000u*168u;
                host.event={UsbHostEventKind::Detached,1,17000};
                balancing_app_poll();
                assert(!applicationObservation()->usbHost.connected);
            } else assert(usb->disconnect(1,17000));
            pre(18000,true); res=tick(18000); drain();
            assert(res.control.sequence.state==RobotState::Balancing &&
                   res.control.appliedReference->forwardVelocityMps==0);
            attachment=2; serial=0;
            if (usbHostMode) {
                DWT->CYCCNT=19000u*168u;
                host.event={UsbHostEventKind::Ready,2,19000,hostInterface};
                balancing_app_poll();
                assert(applicationObservation()->usbHost.connected);
            } else assert(usb->connect(2,19000));
            auto second=[&](std::uint64_t at,unsigned buttons) {
                std::array<std::uint8_t,4> d{1,128,128,static_cast<std::uint8_t>(buttons)};
                deliver(at-20,d);
            };
            pre(20000,true); second(20000,0); res=tick(20000); drain();
            pre(22000,true); second(22000,2); res=tick(22000); drain();
            nak(22980);
            pre(24000,true); second(24000,2); res=tick(24000);
            assert(res.control.sequence.state==RobotState::Disarmed && res.outputInhibited);
            auto c=drain(); assert(c.stop==4 && c.zero==1 && c.current==0);
            std::puts("PASS: USB report to Application ARM, motion, disconnect, DISARM in mock CAN");
            return 0;
        }
        pre(2000,false); request(RemoteRequestKind::SelectSource,1,WireInputSource::CanRemote);
        auto res=tick(2000); assert(res.control.sequence.state==RobotState::Disarmed);
        auto c=drain(); assert(c.stop==4 && c.zero==1 && c.torque==0);
        pre(4000,false); rx(*encodeMotionCommand({0,0}));
        if(physical) request(RemoteRequestKind::Arm,2); // 中立継続未成立
        res=tick(4000); assert(res.control.sequence.state==RobotState::Disarmed);
        if(physical){c=drain();assert(c.enable==0 && c.torque==0 && c.current==0);}else drain();
        pre(6000,false); rx(*encodeMotionCommand({0,0}));
        res=tick(6000); assert(applicationObservation()->operatorTarget->operator_ready); drain();
        pre(8000,false); request(RemoteRequestKind::Arm,physical?3:2);
        res=tick(8000);
        if (invalid || invalidModel || invalidRsDeadline || invalidWheelDeadline || physicalUnverified || physicalNoWatchdog) {
            assert(res.control.sequence.state==RobotState::Disarmed && res.outputInhibited);
            c=drain(); assert(c.enable==0 && c.torque==0 && c.current==0);
            std::puts("PASS: invalid conversion, model or independent deadline prevents SIL ARM");
            return 0;
        }
        assert(res.control.sequence.state==RobotState::Arming && res.outputInhibited);
        c=drain(); assert(c.enable==3 && c.zero==1 && c.torque==0);
        if (referenceActive) {
            DWT->CYCCNT+=168u;
            assert(!resetApplicationWheelReference()); // ARMING even when queues drain
        }
        // 先に3軸だけの送信が終わる。第4軸の旧RXで確認を成立させない。
        pre(10000,true);
        res=tick(10000); assert(res.control.sequence.state==RobotState::Arming);
        c=drain(); assert(c.enable==1 && c.zero==1);
        pre(12000,true);
        res=tick(12000); assert(res.control.sequence.state==RobotState::Balancing && res.outputInhibited);
        c=drain(); assert(c.zero==1 && c.torque==0);
        if(nonlinear){
            for(unsigned i=0;i<4;++i)assert(peer.enableCount[i]==1&&peer.stopCount[i]==1&&peer.enabled[i]);
            double peak=0,legErr=0,motorPeak=0,forward=0,reverse=0,estL=0,estX=0,estRate=0,lastX=0;
            unsigned cycles=0;
            const auto startCurrentCount=peer.currentCount;
            const unsigned runTicks=nonlinearTx||nonlinearRx?1500:8000;
            for(unsigned i=0;i<runTicks;++i){
                const std::uint64_t at=14000ull+2000ull*i;
                pre(at,true);rx(*encodeMotionCommand({nonlinear_can::speed(i),0}));
                res=tick(at);
                assert(res.control.sequence.state==RobotState::Balancing&&!res.outputInhibited&&res.control.estimate&&res.frames&&res.frames->fixtureOnly);
                const auto& e=*res.control.estimate;
                estL=std::max(estL,std::abs(double(e.legs[0].mechanism.lengthM)-peer.x[6]));
                estRate=std::max(estRate,std::abs(double(e.legs[0].mechanism.lengthRateMps)-peer.x[7]));
                estX=std::max(estX,std::abs(double(e.chassis.positionM)-peer.x[2]));
                c=drain();
                assert(c.torque==(i%2==0?4u:0u)&&c.current+c.zero==1&&c.stop==0&&c.enable==0);
                for(double t:peer.motorTorque)motorPeak=std::max(motorPeak,std::abs(t));
                peer.step(i>=3000&&i<3100?15:0);
                peak=std::max({peak,std::abs(peer.x[0]-nonlinear_can::canPlant.eq)*180/nonlinear_can::pi,std::abs(peer.x[4])*180/nonlinear_can::pi});
                legErr=std::max(legErr,std::abs(peer.x[6]-.3));
                if(i>=1750&&i<2000)forward+=peer.x[3]/250;
                if(i>=5250&&i<5500)reverse+=peer.x[3]/250;
                if(i==7500)lastX=peer.x[2];
                ++cycles;
                assert(peak<30);
            }
            std::printf("NONLINEAR CAN gas=%d cycles=%u torque_frames=%u current_frames=%u peak_deg=%.5f leg_err_mm=%.5f final_L_mm=%.5f motor_Nm=%.5f forward=%.6f reverse=%.6f final_v=%.6f L_error_mm=%.5f rate_error=%.6f pos_error_m=%.7f\n",
                nonlinearGas,cycles,4*peer.torqueCount[0],peer.currentCount-startCurrentCount,peak,1000*legErr,1000*peer.x[6],motorPeak,forward,reverse,peer.x[3],1000*estL,estRate,estX);
            std::fflush(stdout);
            assert(cycles==runTicks&&legErr<.01);
            if(runTicks==8000){
                assert(std::abs(peer.x[6]-.3)<.001);
                assert(std::abs(forward-.25)<.025&&std::abs(reverse+.25)<.025);
                assert(std::abs(peer.x[3])<.01&&std::abs(peer.x[2]-lastX)<.01);
            }else assert(peer.x[3]>.15); // 走行中の異常注入
            assert(estL<.0002&&estRate<.001&&estX<.000002);
            for(unsigned count:peer.torqueCount)assert(count==runTicks/2);
            assert(peer.currentCount-startCurrentCount==runTicks&&peer.nonzeroCurrentCount>100);
            const auto stopBefore=peer.stopCount;
            std::uint64_t at=14000ull+2000ull*runTicks;
            if(nonlinearTx){
                const auto before=peer.currentCount;
                for(unsigned i=0;i<=3;++i,at+=2000){
                    pre(at,true);rx(*encodeMotionCommand({0,0}));res=tick(at);
                    if(i<3){assert(res.control.sequence.state==RobotState::Balancing);drain(true,false);peer.step(0); }
                    else{assert(res.control.sequence.state==RobotState::Fault&&res.outputInhibited);assert(applicationObservation()->fault->primaryCause==FaultFlags::ExternalFault);}
                }
                assert(peer.currentCount==before&&can2.TSR.aborts!=0);
                // 未完了旧電流はpeerへ渡さず、中止終端を明示配送する。
                for(unsigned i=0;i<3;++i){
                    auto& m=can2.sTxMailBox[i];
                    if(!(m.TIR&CAN_TI0R_TXRQ)||m.TIR&CAN_TI0R_IDE)continue;
                    m.TIR&=~CAN_TI0R_TXRQ;can2.TSR.bits|=(CAN_TSR_TME0<<i)|(CAN_TSR_RQCP0<<(8*i));
                }
                DWT->CYCCNT+=168u;assert(balancing_f446_can2_capture_irq());balancing_f446_can_service();balancing_app_poll();
            }else{
                pre(at,true);
                if(nonlinearRx){pushWheel(0x201,7,1000);assert(balancing_f446_can2_capture_irq());}
                else rx(*encodeEmergencyStop(NodeId::F303));
                res=tick(at);at+=2000;
                assert(res.control.sequence.state==RobotState::Fault&&res.outputInhibited);
                assert(applicationObservation()->fault->primaryCause==(nonlinearRx?FaultFlags::InterlockLost:FaultFlags::EmergencyStop));
            }
            c=drain();assert(c.current==0&&c.torque==0&&c.zero==1);
            // CAN1の停止はCAN2の旧指令中止より先に完了してもよい。
            for(unsigned i=0;i<4;++i)assert(peer.stopCount[i]==stopBefore[i]+1&&!peer.enabled[i]&&peer.motorTorque[i]==0);
            assert(peer.current[0]==0&&peer.current[1]==0);
            pre(at,true);rx(*encodeMotionCommand({0,0}));res=tick(at);c=drain();
            assert(res.control.sequence.state==RobotState::Fault&&res.outputInhibited&&c.current==0&&c.torque==0&&c.enable==0);
            std::printf("PASS nonlinear CAN %s: fault stop delivered all six axes; no auto restart\n",nonlinearTx?"TX timeout":nonlinearRx?"RX loss":"E-STOP");
            return 0;
        }
        // 通常運転: 500Hzの車輪電流と250Hzの脚トルク。背景診断も同じschedulerを通る。
        unsigned rsCount=0, wheelCount=0;
        float previousRef=0;
        for (std::uint64_t at=14000;at<=24000;at+=2000) {
            pre(at,true);
            rx(*encodeMotionCommand({0.3f,0.1f}));
            res=tick(at);
            assert(res.control.sequence.state==RobotState::Balancing && !res.outputInhibited);
            assert(res.control.appliedReference && res.frames && res.frames->fixtureOnly==!physical);
            assert(res.control.appliedReference->forwardVelocityMps>0);
            if(at>14000) assert(res.control.appliedReference->positionM>previousRef);
            previousRef=res.control.appliedReference->positionM;
            c=drain();
            assert(c.torque==((at-14000)%4000==0?4u:0u) && c.current==1);
            rsCount+=c.torque; wheelCount+=c.current;
        }
        assert(rsCount==12 && wheelCount==6);
        if(physical) {
            assert(applicationObservation()->cycle->mechanism==MechanismSafety::Safe);
            pre(26000,true);rx(*encodeEmergencyStop(NodeId::F303));res=tick(26000);
            assert(res.control.sequence.state==RobotState::Fault&&res.outputInhibited);
            c=drain();assert(c.stop==4&&c.zero==1&&c.torque==0&&c.current==0);
            pre(28000,false);res=tick(28000);c=drain();
            assert(res.control.sequence.state==RobotState::Fault&&c.zero==1&&c.enable==0&&c.torque==0&&c.current==0);
            std::puts("PASS: physical configuration to six-axis mock CAN, E-STOP and latched stop");
            return 0;
        }
        if (composeError) {
            // 直前の全軸指令は正常。生成境界が停止用要求も含めて故障しても、
            // 独立した4軸Type4と両輪ゼロが同周期に成立することを確認する。
            pre(26000,true);rx(*encodeMotionCommand({0.3f,0.1f}));
            res=tick(26000);
            assert(res.outputInhibited);
            c=drain();assert(c.stop==4 && c.zero==1 && c.current==0 && c.torque==0);
            pre(28000,false);res=tick(28000);
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(!res.control.motorCommandPreview);
            c=drain();assert(c.zero==1 && c.current==0 && c.torque==0 && c.enable==0);
            std::puts("PASS: six-axis composer failure cannot suppress independent stop output");
            return 0;
        }
        if (referenceActive) {
            DWT->CYCCNT+=168u;
            assert(!resetApplicationWheelReference());
            assert(motorObservation()->motors.c620[0].generation==1);
        }
        if (imuExpiry || powerExpiry) {
            // 直前まで通常の非ゼロ模擬送信。対象だけ新規報告を止める。
            // 電源報告はtickの20us前に採取するため境界の評価は別途明示する。
            const auto before=*applicationObservation();
            assert(before.imu.fresh && before.power.ready && before.power.latest);
            const auto stamp=imuExpiry ? before.imu.receivedAtUs :
                before.power.latest->receivedAtUs;
            const auto deadline=stamp+(imuExpiry?50000u:500000u);
            if (imuExpiry) frozenImuAt=stamp;
            else suppressPower=true;
            assert(deadline>24000u);
            // 2ms制御を維持し、最後の周期だけ採取時刻に合わせる。
            // 電源の期限ちょうどに合わせる20us調整は周期欠落ではない。
            auto at=26000u;
            for (; at<deadline; at+=2000u) {
                // 境界の20us直前に通常tickを重ねない。
                if (deadline-at<1000u) break;
                pre(at,true);
                rx(*encodeMotionCommand({0.3f,0.1f}));
                res=tick(at);
                const auto obs=*applicationObservation();
                assert(obs.imu.fresh && obs.power.ready);
                assert((imuExpiry?obs.imu.receivedAtUs:obs.power.latest->receivedAtUs)==stamp);
                assert(res.control.sequence.state==RobotState::Balancing && !res.outputInhibited);
                c=drain(); assert(c.current==1 && c.zero==0);
            }
            pre(deadline,true); rx(*encodeMotionCommand({0.3f,0.1f}));
            res=tick(deadline);
            const auto expired=*applicationObservation();
            assert(expired.timing.sampled_at_us==deadline);
            assert((imuExpiry?expired.imu.receivedAtUs:expired.power.latest->receivedAtUs)==stamp);
            assert(expired.imu.fresh==!imuExpiry && expired.power.ready==!powerExpiry);
            assert(expired.power.fresh==!powerExpiry);
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(!res.control.mathematicalTorques && !res.control.motorCommandPreview);
            assert(expired.fault && expired.fault->primaryCause==FaultFlags::InterlockLost);
            if (imuExpiry) assert(res.control.estimateError==StateEstimateError::ImuUnavailable);
            else assert(res.control.estimate); // 推定値は有効、電源条件だけが不成立
            c=drain(); assert(c.torque==0 && c.current==0 && c.stop==4 && c.zero==1);
            // 新規観測が戻ってもFAULTを保持し、別の明示解除/ARMなしに再開しない。
            frozenImuAt.reset(); suppressPower=false;
            pre(deadline+2000u,true); rx(*encodeMotionCommand({0.3f,0.1f}));
            res=tick(deadline+2000u);
            const auto recovered=*applicationObservation();
            assert(recovered.imu.fresh && recovered.power.ready);
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            c=drain(); assert(c.enable==0 && c.torque==0 && c.current==0 && c.zero==1);
            std::puts(imuExpiry ? "PASS: IMU 50ms expiry and no automatic restart" :
                "PASS: F303 POWER_STATUS 500ms expiry and no automatic restart");
            return 0;
        }
        if (rxLoss || gap) {
            if (rxLoss) {
                pre(26000,true);
                // 片車輪の壊れた報告で連続性が失われ、部分状態から指令を作らない。
                pushWheel(0x201,7,1000); assert(balancing_f446_can2_capture_irq());
                res=tick(26000);
                assert(res.control.estimateError==StateEstimateError::WheelFeedbackUnavailable);
            } else {
                // CANは継続して回収し、制御周期だけを6ms停止させる。
                for (const auto at:{26000u,28000u}) {
                    pre(at,true); balancing_f446_can_service();
                }
                pre(30000,true); res=tick(30000);
                assert(res.control.estimate);
            }
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(applicationObservation()->fault->primaryCause==
                (gap?FaultFlags::ControlTiming:FaultFlags::InterlockLost));
            c=drain(); assert(c.current==0 && c.torque==0 && c.zero==1);
            std::puts("PASS: RX continuity loss or 6ms control gap stops SIL");
            return 0;
        }
        if (txError || estop) {
            pre(26000,true);
            if (estop) rx(*encodeEmergencyStop(NodeId::F303));
            res=tick(26000);
            if (txError) {
                assert(res.control.sequence.state==RobotState::Balancing);
                // 明示的なTXエラーを新規RXとは独立して注入。
                for (unsigned i=0;i<3;++i) {
                    auto& m=can2.sTxMailBox[i];
                    if (!(m.TIR&CAN_TI0R_TXRQ) || (m.TIR&CAN_TI0R_IDE)) continue;
                    m.TIR&=~CAN_TI0R_TXRQ;
                    can2.TSR.bits|=(CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|CAN_TSR_TERR0)<<(8*i));
                }
                DWT->CYCCNT+=168u;
                assert(balancing_f446_can2_capture_irq());
                balancing_f446_can_service(); balancing_app_poll();
                drain();
                pre(28000,true); res=tick(28000);
            }
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(applicationObservation()->fault->primaryCause==
                (estop?FaultFlags::EmergencyStop:FaultFlags::ExternalFault));
            c=drain(); assert(c.current==0 && c.torque==0 && c.zero==1);
            std::puts("PASS: emergency stop or confirmed TX error inhibits normal SIL output");
            return 0;
        }
        if (rsTimeout) {
            // CAN2は正常完了を続け、RS06だけを滞留させる。
            for (std::uint64_t at=26000;at<=36000;at+=2000) {
                pre(at,true); res=tick(at);
                if (at<36000) assert(res.control.sequence.state==RobotState::Balancing);
                drain(false,true);
            }
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(applicationObservation()->fault->primaryCause==FaultFlags::ExternalFault);
            assert(can1.TSR.aborts!=0u);
            std::puts("PASS: independent RS06 TX terminal deadline despite fresh RX");
            return 0;
        }
        if (timeout || stale) {
            // 新規のRXを維持し、C620の送信終端だけを失わせる。受信鮮度で代用しない。
            const auto faultAt=26000u+p.tx.c620TxTimeoutUs;
            for (std::uint64_t at=26000;at<=faultAt;at+=2000) {
                pre(at,true); res=tick(at);
                if (at<faultAt) assert(res.control.sequence.state==RobotState::Balancing);
                drain(true,false);
                if (stale && at==28000) {
                    // 26000の旧世代を正常終端させても現在世代の鮮度にはならない。
                    for (unsigned i=0;i<3;++i) {
                        auto& m=can2.sTxMailBox[i];
                        if (!(m.TIR&CAN_TI0R_TXRQ) || (m.TIR&CAN_TI0R_IDE)) continue;
                        m.TIR&=~CAN_TI0R_TXRQ;
                        can2.TSR.bits|=(CAN_TSR_TME0<<i)|((CAN_TSR_RQCP0|CAN_TSR_TXOK0)<<(8*i));
                    }
                    DWT->CYCCNT+=168u;
                    assert(balancing_f446_can2_capture_irq());
                    balancing_f446_can_service(); balancing_app_poll();
                    drain(true,false);
                }
            }
            assert(res.control.sequence.state==RobotState::Fault && res.outputInhibited);
            assert(applicationObservation()->fault->primaryCause==FaultFlags::ExternalFault);
            assert(can2.TSR.aborts!=0u);
            std::puts("PASS: independent C620 TX terminal deadline despite fresh RX");
            return 0;
        }
        // 中立/通信断で速度が減速して0になり、現在位置基準へ復帰する。
        for (std::uint64_t at=26000;at<=64000;at+=2000) {
            pre(at,true,1000+static_cast<unsigned>((at-24000)/2000));
            res=tick(at); drain();
        }
        assert(res.control.appliedReference->forwardVelocityMps==0);
        assert(std::fabs(res.control.appliedReference->positionM-res.control.estimate->chassis.positionM)<=0.2f+1e-5f);
        assert(applicationObservation()->operatorTarget->waiting_neutral);
        // 通信復帰でも非中立入力だけでは再開しない。2回の中立報告後だけ再開。
        pre(66000,true); rx(*encodeMotionCommand({0.3f,0.1f})); res=tick(66000); drain();
        assert(res.control.appliedReference->forwardVelocityMps==0);
        for (const auto at:{68000u,70000u}) {
            pre(at,true); rx(*encodeMotionCommand({0,0})); res=tick(at); drain();
        }
        assert(applicationObservation()->operatorTarget->operator_ready);
        pre(72000,true); rx(*encodeMotionCommand({0.3f,0.1f})); res=tick(72000); drain();
        assert(res.control.appliedReference->forwardVelocityMps>0);
        // 旧非ゼロフレームを保持してDISARM。中止要求だけで終端とみなさない。
        pre(74000,true); res=tick(74000); drain(true,true);
        pre(76000,true); request(RemoteRequestKind::Disarm,3);
        res=tick(76000);
        assert(res.control.sequence.state==RobotState::Disarmed && res.outputInhibited);
        assert(can1.TSR.aborts!=0u && can2.TSR.aborts!=0u);
        if (referenceActive) {
            DWT->CYCCNT+=168u;
            assert(!resetApplicationWheelReference()); // old accepted torque / stops
        }
        for (auto* bus:{CAN1,CAN2}) for (unsigned i=0;i<3;++i) {
            auto& m=bus->sTxMailBox[i];
            if (!(m.TIR&CAN_TI0R_TXRQ)) continue;
            if (bus==CAN1) assert(((m.TIR>>27u)&31u)==1u);
            // 旧周期を中止完了させ、後続のゼロ/停止を解放する。
            bus->TSR.bits &= ~(CAN_TSR_TME0<<i);
            m.TIR &= ~CAN_TI0R_TXRQ;
            bus->TSR.bits|=(CAN_TSR_TME0<<i)|(CAN_TSR_RQCP0<<(8*i));
        }
        DWT->CYCCNT+=168u;
        assert(balancing_f446_can1_capture_irq()); assert(balancing_f446_can2_capture_irq());
        balancing_f446_can_service(); balancing_app_poll();
        c=drain(); assert(c.torque==0 && c.current==0 && c.zero==1 && c.stop==4);
        pre(78000,false); res=tick(78000); c=drain();
        assert(res.control.sequence.state==RobotState::Disarmed && c.zero==1 && c.torque==0);
        if (referenceActive) {
            DWT->CYCCNT+=168u;
            assert(resetApplicationWheelReference()); // only after stop terminals
            pre(80000,false); res=tick(80000);drain();
            assert(res.control.sequence.state==RobotState::Disarmed);
            assert(res.control.estimate && res.control.estimate->chassis.positionM==0);
            assert(motorObservation()->motors.c620[0].generation==2);
        }
        std::puts("PASS: Application full SIL ARM, 250/500Hz, operation reference, abort/stop");
        return 0;
    }

    if (argc == 2 && std::strncmp(argv[1],"--iwdg-",7)==0) {
        using namespace balancing;
        const auto mode=argv[1]+7;
        const auto flags=RCC_CSR_IWDGRSTF|(1u<<27);
        RCC->CSR=flags;
        if (std::strcmp(mode,"uncaptured")!=0) {
            balancing_f446_watchdog_capture_reset_flags();
            RCC->CSR|=1u<<26;
            balancing_f446_watchdog_capture_reset_flags();
            assert(f446WatchdogSummary().rawResetFlags==flags);
        }
        const F446WatchdogConfig enabled{true,true,32,499};
        if (!std::strcmp(mode,"hardware")) FLASH->OPTCR=0;
        if (!std::strcmp(mode,"frozen")) DBGMCU->APB1FZ=DBGMCU_APB1_FZ_DBG_IWDG_STOP;
        if (!std::strcmp(mode,"initfail")) iwdgInitResult=HAL_TIMEOUT;
        if (std::strcmp(mode,"unbound")!=0) {
            assert(balancing_app_init());
            assert(startCanObservation(&handle,&handle2,{},false));
        }
        if (!std::strcmp(mode,"late")) {
            balancing_app_begin_control_tick(1);
            balancing_f446_can_service();balancing_app_control_tick();
        }
        auto config=enabled;
        if (!std::strcmp(mode,"unverified")) config.verified=false;
        if (!std::strcmp(mode,"invalid")) config.reload=4096;
        if (!std::strcmp(mode,"invalidzero")) config.reload=0;
        const bool disabled=!std::strcmp(mode,"disabled");
        const auto result=disabled?balancing_f446_watchdog_start():startF446Watchdog(config);
        const bool success=!std::strcmp(mode,"success")
#if !defined(NDEBUG)
            || !std::strcmp(mode,"frozen")
#endif
            ;
        const bool attempted=success || !std::strcmp(mode,"initfail");
        assert(result==(disabled?BF446_WATCHDOG_DISABLED:success?BF446_WATCHDOG_STARTED:BF446_WATCHDOG_FAILED));
        assert(iwdgInitCalls==unsigned(attempted) && resetClearCalls==unsigned(attempted));
        auto diag=f446WatchdogSummary();
        assert(diag.state==result && diag.attempted==attempted);
        if (!attempted) assert(!diag.initResult && (RCC->CSR&flags)==flags);
        if (attempted) {
            assert(iwdgLastInit.Instance==IWDG && iwdgLastInit.Init.Prescaler==IWDG_PRESCALER_32);
            assert(iwdgLastInit.Init.Reload==499 && diag.initResult==std::uint32_t(iwdgInitResult));
        }
        assert(startF446Watchdog(enabled)==BF446_WATCHDOG_FAILED);
        assert(iwdgInitCalls==unsigned(attempted));
        if (attempted) assert(!bindApplicationWatchdog({nullptr,[](void*) noexcept{return true;},true}));
        const auto cycle=[&](unsigned seq,bool collect=true,bool advance=true){
            if(advance) DWT->CYCCNT+=168u*2000u;
            balancing_app_begin_control_tick(seq);
            if(collect) balancing_f446_can_service();
            balancing_app_control_tick();
        };
        if(success) {
            cycle(1);assert(iwdgRefreshCalls==1);
            assert(!balancing_app_init()); // 既存証跡を初期化で破棄しない
            Can2ObservationProfile rejected{};
            rejected.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
            assert(!initializeCan2Observation(rejected));
            assert(applicationObservation()->watchdog.successes==1);
            cycle(2);assert(iwdgRefreshCalls==2);
            for(unsigned i=0;i<10;++i) balancing_app_poll();
            assert(iwdgRefreshCalls==2);
            cycle(2);cycle(4);cycle(5,false);assert(iwdgRefreshCalls==2);
            cycle(6);assert(iwdgRefreshCalls==3);
            cycle(7,true,false);assert(iwdgRefreshCalls==3);
            // バス故障時の正常な停止処理完了は更新可能。
            can1.ESR=CAN_ESR_BOFF;
            assert(balancing_f446_can1_capture_irq());
            cycle(8); // 時刻停止で拒否した番号7の次は欠落扱い
            assert(iwdgRefreshCalls==3);
            cycle(9);assert(iwdgRefreshCalls==4);
            assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
            iwdgRefreshResult=HAL_ERROR;
            cycle(10);assert(iwdgRefreshCalls==5 && f446WatchdogSummary().refreshFailed);
            iwdgRefreshResult=HAL_OK;
            cycle(11);assert(iwdgRefreshCalls==5);
        } else if(attempted || disabled) {
            cycle(1);cycle(2);
            assert(iwdgRefreshCalls==0);
        }
        std::puts("PASS: F446 HAL IWDG startup and completion gate");
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--watchdog") == 0) {
        using namespace balancing;
        // 単体: 番号周回、欠落、古い完了、未完了、逆行、更新失敗を区別する。
        CycleHealthMonitor monitor;
        unsigned refreshCount=0;
        const auto refresh=[](void* context) noexcept {
            ++*static_cast<unsigned*>(context);
            return true;
        };
        WatchdogPort disabled;
        WatchdogPort port{{&refreshCount,refresh,true}};
        const CycleTicket first{0xffffffffu,100};
        assert(monitor.begin(first));
        auto proof=monitor.complete(first,110,true);
        assert(proof && !disabled.refresh(*proof) && refreshCount==0);
        assert(port.refresh(*proof) && refreshCount==1);
        assert(!port.refresh(*proof) && port.summary().rejected==1);
        assert(!monitor.complete(first,120,true));
        const CycleTicket wrap{0,2100};
        assert(monitor.begin(wrap));
        assert(!monitor.complete(first,2101,true) && monitor.summary().inProgress);
        proof=monitor.complete(wrap,2110,true);
        assert(proof && port.refresh(*proof) && refreshCount==2);
        assert(!monitor.begin({0,2200}) && monitor.summary().duplicateEvents==1);
        assert(!monitor.begin({0xffffffffu,2200}) && monitor.summary().oldEvents==1);
        const CycleTicket gap{3,8100};
        assert(monitor.begin(gap));
        assert(!monitor.complete(gap,8110,true) && monitor.summary().missedEvents==2);
        const CycleTicket unfinished{4,10100};
        assert(monitor.begin(unfinished));
        const CycleTicket next{5,12100};
        assert(monitor.begin(next));
        assert(!monitor.complete(next,12110,true) && monitor.summary().incompleteCycles==1);
        assert(!monitor.begin({6,12000}) && monitor.summary().clockRegressions==1);
        const CycleTicket failed{6,14100};
        assert(monitor.begin(failed));
        assert(!monitor.complete(failed,14110,false));
        const CycleTicket reversed{7,16100};
        assert(monitor.begin(reversed));
        assert(!monitor.complete(reversed,16099,true));
        const CycleTicket recovered{8,18100};
        assert(monitor.begin(recovered));
        proof=monitor.complete(recovered,18110,true);
        assert(proof && port.refresh(*proof) && refreshCount==3);
        WatchdogPort bad{{nullptr,[](void*) noexcept { return false; },true}};
        assert(!bad.refresh(*proof) && bad.summary().failures==1);
        assert(!bad.refresh(*proof) && bad.summary().rejected==1);
        assert(!port.refresh({{9,18000},18001}));

        // Application実行経路: CAN回収前の開始証跡と処理完了を照合。
        refreshCount=0;
        Can2ObservationProfile profile{};
        profile.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        profile.operatorConfig={100000,20000,2.0f,3.0f,0.01f,0.01f,1.0f,1.0f,true};
        profile.watchdog={&refreshCount,refresh,true};
        assert(initializeCan2Observation(profile));
        balancing_app_begin_control_tick(1);
        balancing_app_control_tick(); // CAN時計・観測が未成立
        assert(refreshCount==0);
        expectSelfDefinedCan2=true;
        assert(startCanObservation(&handle,&handle2,{},true));
        const auto cycle=[&](std::uint32_t seq,bool collect=true) {
            DWT->CYCCNT+=168u*2000u;
            balancing_app_begin_control_tick(seq);
            if (collect) balancing_f446_can_service();
            balancing_app_control_tick();
        };
        cycle(1); assert(refreshCount==1);
        cycle(2); assert(refreshCount==2);
        for (unsigned i=0;i<10;++i) balancing_app_poll();
        assert(refreshCount==2);
        cycle(2); assert(refreshCount==2);
        cycle(5); assert(refreshCount==2);
        assert(applicationObservation()->cycleHealth.missedEvents==2);
        cycle(6,false); assert(refreshCount==2);
        assert(applicationObservation()->cycleHealth.incompleteCycles==1);
        cycle(7); assert(refreshCount==3);
        // 番号なしの旧APIは診断試験には使えるが更新証跡を発行しない。
        DWT->CYCCNT+=168u*2000u;
        balancing_f446_can_service(); balancing_app_control_tick();
        assert(refreshCount==3 && !applicationObservation()->cycleHealth.refreshEligible);
        // 非常停止でFAULTに遷移しても停止処理が完了すれば更新を継続する。
        can2.sFIFOMailBox[0]={(0x0004fc01u<<3u)|CAN_RI0R_IDE,0,0,0};
        can2.RF0R.count=1;
        assert(balancing_f446_can2_capture_irq());
        cycle(8);
        assert(applicationObservation()->fault->primaryCause==FaultFlags::EmergencyStop);
        assert(refreshCount==4);
        cycle(9); assert(refreshCount==5);
        // 開始だけで停止した周期はpollを繰り返しても更新されない。
        DWT->CYCCNT+=168u*2000u;
        balancing_app_begin_control_tick(10);
        for (unsigned i=0;i<10;++i) balancing_app_poll();
        assert(refreshCount==5 && applicationObservation()->cycleHealth.inProgress);
        cycle(11); assert(refreshCount==5);
        cycle(12); assert(refreshCount==6);
        assert(applicationObservation()->watchdog.successes==6);
        std::puts("PASS: numbered control completion, watchdog gating, FAULT processing and no background refresh");
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--can2-attitude") == 0) {
        using namespace balancing;
        using namespace balancing::protocol;
        // 数学fixtureだけを使用。実機取付やBNO055の新規性を認定しない。
        AttitudeFilterConfig cfg{{{0,1,2},{1,1,1},true},2,9.0f,11.0f,0.1f,0.05f,true,0.1f};
        ImuAttitudeSource filter{cfg};
        assert(filter.configured());
        filterFixture=&filter;
        Can2ObservationProfile profile{};
        profile.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        assert(initializeCan2Observation(profile));
        expectSelfDefinedCan2=true;
        assert(startCanObservation(&handle,&handle2,{},true));
        std::array<unsigned,4> counts{};
        const auto tick=[&](bool fresh) {
            DWT->CYCCNT+=168u*2000u;
            balancing_f446_can_service();
            balancing_app_control_tick();
            const auto obs=applicationObservation();
            assert(obs && obs->timing.sample_valid && !obs->cycle->motorCommandPreview);
            balancing_app_poll();
            auto& box=can2.sTxMailBox[0];
            if (!(box.TIR&CAN_TI0R_TXRQ)) return;
            const auto id=box.TIR>>3u;
            if (id>=0x0cc04c01u && id<=0x0cc04c04u) {
                ++counts[id-0x0cc04c01u];
                if (id!=0x0cc04c01u) {
                    assert(fresh && obs->imu.valid && obs->imu.fresh);
                    CanFrame frame{id,{},static_cast<std::uint8_t>(box.TDTR&15u),true};
                    for (unsigned i=0;i<4;++i) {
                        frame.data[i]=static_cast<std::uint8_t>(box.TDLR>>(8u*i));
                        frame.data[i+4]=static_cast<std::uint8_t>(box.TDHR>>(8u*i));
                    }
                    auto decoded=decodeDiagnostic(frame);
                    assert(decoded);
                    if (id==0x0cc04c02u) {
                        const auto angle=std::get<AttitudeAngle>(*decoded);
                        assert(std::fabs(angle.pitchRad-obs->imu.pitchRad)<1e-6f);
                        assert(std::fabs(angle.rollRad-obs->imu.rollRad)<1e-6f);
                    } else if (id==0x0cc04c03u) {
                        const auto rate=std::get<AttitudeRate>(*decoded);
                        assert(std::fabs(rate.pitchRadS-obs->imu.pitchRateRadS)<1e-6f);
                        assert(std::fabs(rate.rollRadS-obs->imu.rollRateRadS)<1e-6f);
                    } else {
                        assert(std::fabs(std::get<YawRate>(*decoded).yawRadS-obs->imu.yawRateRadS)<1e-6f);
                    }
                }
            }
            can2.TSR.bits&=~CAN_TSR_TME0;
            box.TIR&=~CAN_TI0R_TXRQ;
            can2.TSR.bits|=CAN_TSR_TME0|CAN_TSR_RQCP0|CAN_TSR_TXOK0;
            DWT->CYCCNT+=168u;
            assert(balancing_f446_can2_capture_irq());
        };
        tick(false);
        assert(counts[1]==0 && counts[2]==0 && counts[3]==0);
        // 独立した静止証明付きの人工サンプルでバイアスを確立。
        for (unsigned i=0;i<2;++i) {
            auto now=*observationClockUs();
            TimedImuSample sample{{{0,0,9.8f},{0.01f,0.02f,0.03f}},now,now,true};
            assert(filter.accept(sample,true,now));
            tick(false);
        }
        assert(filter.biasReady());
        assert(!filter.attitude(*observationClockUs()).valid);
        // 傾きと角速度を持つ新規サンプルを取得し、3種類の実codec送信を確認。
        auto now=*observationClockUs();
        TimedImuSample sample{{{0.98f,0,9.75f},{0.11f,0.22f,0.33f}},now,now,true};
        assert(filter.accept(sample,false,now));
        for (unsigned i=0;i<15;++i) tick(true);
        assert(counts[1]==1 && counts[2]==1 && counts[3]==1);
        // 50ms鮮度期限後は次の100ms周期でも旧姿勢を送信しない。
        for (unsigned i=0;i<100;++i) tick(false);
        assert(!applicationObservation()->imu.fresh);
        assert(counts[1]==1 && counts[2]==1 && counts[3]==1 && counts[0]>=2);
        filterFixture=nullptr;
        std::puts("PASS: actual attitude filter -> Application -> CAN2 codec; stale attitude withheld");
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--can2-unconfigured-status") == 0) {
        using namespace balancing;
        using namespace balancing::protocol;
        Can2ObservationProfile profile{};
        profile.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        // 実機のロジック試験と同じく操作設定を未検証のまま保持する。
        // 状態通知のために人工の速度上限を設定してはならない。
        assert(initializeCan2Observation(profile));
        expectSelfDefinedCan2=true;
        assert(startCanObservation(&handle,&handle2,{},true));
        const auto tick=[&] {
            DWT->CYCCNT+=168u*2000u;
            balancing_f446_can_service();
            balancing_app_control_tick();
            assert(applicationObservation()->timing.sample_valid);
            assert(!applicationObservation()->operatorTarget);
        };
        const auto status=[&](WireRobotState state) {
            balancing_app_poll();
            assert(can2.sTxMailBox[0].TIR&CAN_TI0R_TXRQ);
            assert((can2.sTxMailBox[0].TIR>>3u)==0x0cc04c01u);
            const auto low=can2.sTxMailBox[0].TDLR;
            // 操作元は既定USB（0）だが、操作目標は依然として未初期化。
            assert((low&0xffffu)==static_cast<std::uint8_t>(state));
            can2.TSR.bits&=~CAN_TSR_TME0;
            can2.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
            can2.TSR.bits|=CAN_TSR_TME0|CAN_TSR_RQCP0|CAN_TSR_TXOK0;
            DWT->CYCCNT+=168u;
            assert(balancing_f446_can2_capture_irq());
            tick();
        };
        tick();
        status(WireRobotState::Disarmed);
        // F303の実プロトコルと同じFAULT通知を注入し、500Hz周期で消費。
        can2.sFIFOMailBox[0]={(0x0840bc03u<<3u)|CAN_RI0R_IDE,8,0x00000003u,0x00000100u};
        can2.RF0R.count=1;
        assert(balancing_f446_can2_capture_irq());
        tick();
        assert(applicationObservation()->power.fresh);
        assert(!applicationObservation()->power.ready);
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        for (unsigned i=0;i<50;++i) tick();
        status(WireRobotState::Fault);
        assert(!applicationObservation()->cycle->motorCommandPreview);
        std::puts("PASS: unconfigured operator does not suppress periodic ROBOT_STATUS; drive remains disabled");
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--can2-services") == 0) {
        using namespace balancing;
        using namespace balancing::protocol;
        // 全値はホストfixture。未設定のまま自作フィルタだけを開くことはできない。
        assert(!startCanObservation(&handle,&handle2,{},true));
        assert(!applicationCan2Link());
        std::array<DiagnosticSlot,4> important{};
        Can2ObservationProfile profile{};
        profile.communication={200000,100000,20000,20,1000,4,0xCA2u,false};
        profile.operatorConfig={100000,20000,2.0f,3.0f,0.01f,0.01f,1.0f,1.0f,true};
        profile.faultSlots=important.data();
        profile.faultCapacity=important.size();
        assert(initializeCan2Observation(profile));
        expectSelfDefinedCan2=true;
        assert(startCanObservation(&handle,&handle2,{},true));
        assert(!startCanObservation(&handle,&handle2,{},false));
        const auto expected=makeCan2FilterPlan(true);
        for (unsigned i=0;i<expected.count;++i) {
            const auto& f=installedFilters[14+i];
            assert(((f.FilterIdHigh<<16u)|f.FilterIdLow)==expected.entries[i].first);
            assert(((f.FilterMaskIdHigh<<16u)|f.FilterMaskIdLow)==expected.entries[i].second);
        }
        const auto rx=[&](std::uint32_t id,unsigned dlc,std::uint32_t low=0,std::uint32_t high=0) {
            DWT->CYCCNT+=168u*100u;
            can2.sFIFOMailBox[0]={(id<<3u)|CAN_RI0R_IDE,dlc,low,high};
            can2.RF0R.count=1;
            assert(balancing_f446_can2_capture_irq());
        };
        const auto tick=[&] {
            DWT->CYCCNT+=168u*2000u;
            balancing_f446_can_service();
            balancing_app_control_tick();
            assert(applicationObservation()->timing.sample_valid);
        };
        const auto send=[&](std::uint32_t expectedId) {
            balancing_app_poll();
            // 診断/応答でモータ用の全メールボックスを占有しない。
            assert((can2.sTxMailBox[0].TIR&CAN_TI0R_TXRQ)!=0u);
            assert((can2.sTxMailBox[0].TIR>>3u)==expectedId);
            assert((can2.sTxMailBox[1].TIR&CAN_TI0R_TXRQ)==0u);
            assert((can2.sTxMailBox[2].TIR&CAN_TI0R_TXRQ)==0u);
            const auto low=can2.sTxMailBox[0].TDLR, high=can2.sTxMailBox[0].TDHR;
            can2.TSR.bits&=~CAN_TSR_TME0;
            can2.sTxMailBox[0].TIR&=~CAN_TI0R_TXRQ;
            can2.TSR.bits|=CAN_TSR_TME0|CAN_TSR_RQCP0|CAN_TSR_TXOK0;
            DWT->CYCCNT+=168u;
            assert(balancing_f446_can2_capture_irq());
            tick();
            return std::array<std::uint32_t,2>{low,high};
        };
        // 独立した固定IDとワイヤ値で、IRQからApplicationまで実配線以外を確認。
        rx(0x0840bc03,8,0x34128002,0x00000100);
        tick();
        auto obs=applicationObservation();
        assert(obs->power.ready && obs->power.latest->receivedAtUs==100);
        assert(obs->power.latest->wire->faultBits==0x1234);
        // USB選択中のPi ARMはUnauthorized。選択変更後も未検証パラメータでARM不可。
        rx(0x0880c402,2,0x0100);
        tick();
        auto response=send(0x08804c06);
        assert(response[0]==0x02000100 && (response[1]&0xffu)==5);
        rx(0x0880c405,3,0x00010200);
        tick();
        response=send(0x08804c06);
        assert(response[0]==0x05000200 && (response[1]&0xffu)==0);
        assert(applicationObservation()->operatorTarget->source==OperatorSource::CanRemote);
        rx(0x0880c402,2,0x0300);
        tick();
        response=send(0x08804c06);
        assert(response[0]==0x02000300 && (response[1]&0xffu)==3);
        // 同じ周期でARMとE-STOPが来てもFAULTが先。応答満杯と無関係。
        rx(0x0880c402,2,0x0400);
        rx(0x0004fc01,0);
        tick();
        obs=applicationObservation();
        assert(obs->cycle->sequence.state==RobotState::Fault);
        assert(obs->fault && obs->fault->primaryCause==FaultFlags::EmergencyStop);
        assert(obs->diagnostics.importantPending==1 && !obs->cycle->motorCommandPreview);
        // 実ApplicationのFaultRecordを3フレームへ配送し、終端まで保持。
        const auto first=send(0x04c04c20);
        const auto second=send(0x04c04c21);
        const auto third=send(0x04c04c22);
        assert((first[0]&0xffffu)==(second[0]&0xffffu));
        assert((second[0]&0xffffu)==(third[0]&0xffffu));
        assert(applicationObservation()->diagnostics.importantPending==0);
        for (const auto& mailbox:can1.sTxMailBox) assert(!(mailbox.TIR&CAN_TI0R_TXRQ));
        // 解除権限は非駆動profileでは未接続。再ARMもしない。
        rx(0x0880c404,2,0x0500);
        tick();
        assert(applicationObservation()->cycle->sequence.state==RobotState::Fault);
        std::puts("PASS: CAN2 opt-in filters, IRQ, application cycle, remote response and three fault frames");
        return 0;
    }

    if (argc == 2 && std::strcmp(argv[1], "--motor-observation") == 0) {
        using namespace balancing;
        MotorObservationConfig config{{{11,12,13,14},0x5a},true,{{{4000,true},{4000,true}}}};
        assert(!motorObservation() && !observationClockUs());
        assert(startCanObservation(&handle,&handle2,config));
        assert(!motorObservation());
        for (unsigned id = 12; id <= 14; ++id) {
            DWT->CYCCNT += 168;
            pushReceive(id);
            assert(balancing_f446_can1_capture_irq());
        }
        pushWheel(0x202);
        assert(balancing_f446_can2_capture_irq());
        balancing_f446_can_service();
        auto snap = motorObservation();
        assert(snap && snap->rs06MappingVerified && snap->motors.sampledAtUs == 3);
        for (const auto& axis : snap->motors.rs06) assert(axis.latest && axis.fresh);
        for (const auto& axis : snap->motors.c620) assert(axis.latest && axis.fresh && axis.position);
        DWT->CYCCNT += 168000;
        pushWheel(0x201,8,3000);
        assert(balancing_f446_can2_capture_irq());
        pushWheel(0x201,8,6000);
        assert(balancing_f446_can2_capture_irq());
        balancing_f446_can_service();
        snap = motorObservation();
        assert(snap->motors.c620[0].position->counts == 6000);
        assert(snap->motors.c620[0].latest->sequence == 3);
        DWT->CYCCNT += 168;
        pushReceive(11,0x33); // 異なる主機IDは既存報告を上書きしない
        assert(balancing_f446_can1_capture_irq());
        can2.ESR = CAN_ESR_BOFF;
        assert(balancing_f446_can2_capture_irq());
        balancing_f446_can_service();
        const auto failed = *motorObservation();
        assert(failed.can2BusOff && failed.observedFaults == FaultFlags::BusOff);
        assert(failed.motors.rs06[0].latest->receivedAtUs == 0);
        assert(!failed.motors.c620[0].position && !failed.motors.c620[1].position);
        assert(motorObservation()->observedFaults == FaultFlags::BusOff);
        DWT->CYCCNT += 168;
        can2.ESR = 0;
        assert(balancing_f446_can2_capture_irq());
        balancing_f446_can_service();
        snap = motorObservation();
        assert(!snap->can2BusOff && snap->observedFaults == FaultFlags::BusOff);
        assert(!acknowledgeMotorObservation(failed.generation));
        assert(acknowledgeMotorObservation(snap->generation));
        DWT->CYCCNT += 168u*30000u;
        balancing_f446_can_service();
        snap = motorObservation();
        assert(snap->observedFaults == FaultFlags::None);
        for (const auto& axis : snap->motors.rs06) assert(axis.latest && !axis.fresh);
        for (const auto& axis : snap->motors.c620) assert(axis.latest && !axis.fresh && !axis.position);
        for (const auto* bus : {CAN1,CAN2}) {
            for (const auto& mailbox : bus->sTxMailBox) assert((mailbox.TIR & CAN_TI0R_TXRQ)==0);
        }
        std::puts("PASS: real runtime receive-only six-axis observation");
        return 0;
    }

    assert(!balancing_f446_can_start(nullptr, &handle2));
    assert(!balancing_f446_can_start(&handle2, &handle));
    assert(!balancing_f446_can1_capture_irq());
    assert(!balancing_f446_can2_capture_irq());
    assert(!balancing_f446_can1_snapshot(&snapshot));
    assert(!balancing_f446_can2_snapshot(&wheels));
    balancing_f446_can_service();

    // デバッガ未接続相当の状態から、DWTを検査する前にTRCENAを
    // 有効化する。カウンタ非搭載の拒否は維持し、CANは開始しない。
    CoreDebug->DEMCR = 0u;
    DWT->CTRL = DWT_CTRL_NOCYCCNT_Msk;
    assert(!balancing_f446_can_start(&handle, &handle2));
    assert(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk);
    assert(!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk));
    DWT->CTRL = 0u;
    assert(filterCount == 0u && startCount == 0u);
    for (int bank : {14,15,27}) {
        filterFailsBank=bank;
        assert(!balancing_f446_can_start(&handle,&handle2) && startCount==0u);
        assert(!balancing_f446_can1_snapshot(&snapshot) && !balancing_f446_can2_snapshot(&wheels));
    }
    filterFailsBank=-1;
    // 古い有効設定が残っていてもCAN2所有バンクを明示的に無効化する。
    for (unsigned bank=15;bank<28;++bank) installedFilters[bank].FilterActivation=ENABLE;
    // CAN2の起動が失敗したら、先に成功したCAN1も停止する。
    startFailsBus = 1;
    assert(!balancing_f446_can_start(&handle, &handle2));
    assert(stopCount == 1u && handle.State == HAL_CAN_STATE_READY);
    startFailsBus = -1;
    irqEnableFailsBus = 1;
    assert(!balancing_f446_can_start(&handle, &handle2) && stopCount == 3u);
    assert(!balancing_f446_can1_capture_irq() && !balancing_f446_can2_capture_irq());
    assert(enabledNotifications[0] == 0u && enabledNotifications[1] == 0u);
    assert(!balancing_f446_can2_snapshot(&wheels));

    irqEnableFailsBus = -1;
    DWT->CYCCNT = 0xfffffff0u;
    assert(balancing_f446_can_start(&handle, &handle2));
    assert((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u);
    assert((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0u);
    const auto count = startCount;
    assert(balancing_f446_can_start(&handle, &handle2) && startCount == count);
    assert(!balancing_f446_can_start(&handle2, &handle));
    assert(!balancing_f446_can1_snapshot(nullptr));
    assert(!balancing_f446_can2_snapshot(nullptr));
    for (std::size_t bank : {0u,1u}) {
        const auto& f=installedFilters[bank];
        assert(f.FilterBank==bank && f.SlaveStartFilterBank==14u);
        assert(f.FilterMode==CAN_FILTERMODE_IDMASK && f.FilterScale==CAN_FILTERSCALE_32BIT);
        assert(f.FilterActivation==ENABLE && f.FilterFIFOAssignment==CAN_FILTER_FIFO0);
        assert(f.FilterIdHigh==((bank==0?2u:24u)<<11u));
        assert(f.FilterIdLow==CAN_RI0R_IDE && f.FilterMaskIdHigh==0xf800u);
        assert(f.FilterMaskIdLow==(CAN_RI0R_IDE|CAN_RI0R_RTR));
    }
    for (std::size_t bank=14;bank<28;++bank) {
        const auto& f=installedFilters[bank];
        assert(f.FilterBank==bank && f.SlaveStartFilterBank==14u);
        assert(f.FilterMode==CAN_FILTERMODE_IDLIST && f.FilterScale==CAN_FILTERSCALE_32BIT);
        assert(f.FilterFIFOAssignment==CAN_FILTER_FIFO0);
        assert(f.FilterActivation==(bank==14?ENABLE:DISABLE));
        assert(f.FilterIdHigh==(bank==14?0x4020u:0u));
        assert(f.FilterMaskIdHigh==(bank==14?0x4040u:0u));
        assert(f.FilterIdLow==0u && f.FilterMaskIdLow==0u);
    }

    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_frames == 0u);
    assert(!snapshot.sampled);
    assert(balancing_f446_can2_snapshot(&wheels) && !wheels.sampled);
    assert(balancing_app_init());
    balancing_f446_can_service();
    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_frames == 1u);
    assert(snapshot.last_rx_us == 0u);
    assert(snapshot.sampled && snapshot.sampled_at_us == 0u);
    const auto unconfigured = balancing::motorObservation();
    assert(unconfigured && !unconfigured->rs06MappingVerified);
    assert(unconfigured->observedFaults == balancing::FaultFlags::None);
    for (const auto& axis : unconfigured->motors.rs06) assert(!axis.latest);
    assert(unconfigured->motors.c620[0].latest && !unconfigured->motors.c620[0].position);
    assert(balancing_f446_can2_snapshot(&wheels) && wheels.sampled);
    assert(wheels.left_frames == 1u && wheels.right_frames == 0u);
    assert(wheels.sampled_at_us == snapshot.sampled_at_us);
    balancing_app_control_tick();
    BF446AppTimingSnapshot timing{};
    assert(balancing_app_timing_snapshot(&timing));
    assert(timing.sample_valid && !timing.elapsed_valid);
    const auto initialCycle=balancing::applicationObservation();
    assert(initialCycle->motors && initialCycle->cycle);
    assert(initialCycle->cycle->estimateError==balancing::StateEstimateError::InvalidPeriod);
    assert(initialCycle->cycle->sequence.state==balancing::RobotState::Disarmed);

    DWT->CYCCNT = 0x98u;  // 起動時のカウンタから168サイクル、ちょうど1 us。
    can1.ESR = CAN_ESR_BOFF;
    can1.RF0R.flags = CAN_RF0R_FOVR0;
    pushReceive();
    assert(balancing_f446_can1_capture_irq());
    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_frames == 1u);
    balancing_f446_can_service();
    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_frames == 2u);
    assert(snapshot.last_rx_us == 1u && snapshot.rx_loss_events == 1u);
    assert(snapshot.bus_off && snapshot.bus_off_events == 1u);
    assert(balancing_f446_can2_snapshot(&wheels));
    assert(!wheels.bus_off && wheels.rx_loss_events == 0u);
    assert(snapshot.sampled_at_us == snapshot.last_rx_us);
    balancing_app_control_tick();
    assert(balancing_app_timing_snapshot(&timing));
    assert(timing.elapsed_valid && timing.elapsed_us == 1u);
    const auto faultCycle=balancing::applicationObservation();
    assert(faultCycle->cycle->sequence.state==balancing::RobotState::Fault);
    assert(faultCycle->fault && faultCycle->fault->primaryCause==balancing::FaultFlags::BusOff);
    assert(!faultCycle->cycle->motorCommandPreview);

    DWT->CYCCNT = 0xffffff00u;
    balancing_f446_can_service();  // IRQがない区間を先にサンプルする。
    DWT->CYCCNT = 0x100u;
    can1.ESR = 0;
    pushReceive();
    assert(balancing_f446_can1_capture_irq());
    balancing_f446_can_service();
    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_frames == 3u);
    assert(!snapshot.bus_off && snapshot.bus_off_events == 1u);
    assert(snapshot.last_rx_us == ((std::uint64_t{1} << 32u) + 0x110u) / 168u);
    assert(snapshot.sampled_at_us == snapshot.last_rx_us);
    const auto afterWrap = snapshot.sampled_at_us;
    // CAN2のIRQも同じ時計を読む。短いフレームは分類件数に含めない。
    DWT->CYCCNT += 168u;
    can2.ESR = CAN_ESR_BOFF;
    can2.RF0R.flags = CAN_RF0R_FOVR0;
    pushWheel(0x202u);
    primask = 1u;
    assert(balancing_f446_can2_capture_irq());
    assert(primask == 1u);
    primask = 0u;
    pushWheel(0x201u, 7u);
    assert(balancing_f446_can2_capture_irq());
    balancing_f446_can_service();
    assert(balancing_f446_can2_snapshot(&wheels));
    assert(wheels.rx_frames == 3u && wheels.left_frames == 1u && wheels.right_frames == 1u);
    assert(wheels.bus_off && wheels.bus_off_events == 1u && wheels.rx_loss_events == 1u);
    assert(wheels.last_rx_us == afterWrap + 1u);
    assert(balancing_f446_can1_snapshot(&snapshot));
    assert(!snapshot.bus_off && snapshot.rx_loss_events == 1u);
    assert(snapshot.sampled_at_us == wheels.sampled_at_us);
    can2.ESR = 0;
    // ABOM復帰に新規IRQがない場合も周期外pollで検出する。
    const auto beforeRecovery=balancing::motorObservation()->generation;
    balancing_f446_can_poll();
    assert(balancing::motorObservation()->generation==beforeRecovery);
    assert(balancing_f446_can2_snapshot(&wheels) && !wheels.bus_off);
    balancing_f446_can_service();
    assert(wheels.bus_off_events == 1u);
    balancing_app_control_tick();
    assert(balancing_app_timing_snapshot(&timing));
    assert(timing.sample_valid && timing.sampled_at_us == afterWrap + 1u);
    assert(timing.elapsed_valid && timing.elapsed_us == afterWrap);

    // IRQなしでもserviceの時刻は進む。最後のRX時刻は変更しない。
    DWT->CYCCNT += 168u * 2000u;
    balancing_f446_can_service();
    assert(balancing_f446_can1_snapshot(&snapshot));
    assert(snapshot.last_rx_us == afterWrap && snapshot.sampled_at_us == afterWrap + 2001u);
    balancing_app_control_tick();
    assert(balancing_app_timing_snapshot(&timing));
    assert(timing.elapsed_valid && timing.elapsed_us == 2000u);
    for (const auto* bus : {CAN1, CAN2}) {
        for (const auto& mailbox : bus->sTxMailBox) {
            assert((mailbox.TIR & CAN_TI0R_TXRQ) == 0u);
        }
    }
    // 一方のキューを溢れさせても他方の新規受信は回収できる。
    for (unsigned i = 0; i < 40u; ++i) {
        pushReceive();
        assert(balancing_f446_can1_capture_irq());
    }
    pushWheel(0x202u);
    assert(balancing_f446_can2_capture_irq());
    balancing_f446_can_service();
    assert(balancing_f446_can2_snapshot(&wheels) && wheels.right_frames == 2u);
    assert(balancing_f446_can1_snapshot(&snapshot) && snapshot.rx_loss_events > 1u);
    assert(wheels.rx_loss_events == 1u);
    assert(wheels.sampled_at_us == snapshot.sampled_at_us);
    assert(primask == 0u);
    std::puts("PASS: F446 dual CAN boot, IRQ routing, independent monitors and shared clock wrap");
}
