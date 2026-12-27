#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303PowerBenchConfig.hpp"
#include "balancing/power/F303PowerTrace.hpp"
#include "balancing/power/F303Clock.hpp"
#include "balancing/power/F303BoardGpio.hpp"
#include "balancing_f303_bridge.h"
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>
#include <deque>

using namespace balancing::power;
#define CHECK(x) do { if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef*);
extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef*);
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef*);
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef*);
namespace {
GPIO_TypeDef a,b;
EXTI_TypeDef e;
RCC_TypeDef rcc;
FLASH_TypeDef flash;
DBGMCU_TypeDef dbg;
IWDG_TypeDef iwdg;
std::uint32_t primask{},tick{};
std::vector<std::string> calls;
std::string failure;
bool dmaRunning{},timerRunning{},skipDmaStart{},activeFixture{};
bool lateTick{},liveBusOff{},lateEstop{},lateTps{};
std::optional<balancing::CanFrame> lateRx;
std::deque<balancing::CanFrame> fifo;
std::vector<balancing::CanFrame> sent;
TIM_HandleTypeDef* activeTimer{};
std::uint32_t pendingTx{},terminalTx{};
std::uint16_t* dma{};
constexpr auto enables=GPIO_PIN_5|GPIO_PIN_6;
HAL_StatusTypeDef record(const char* name) {
    calls.emplace_back(name);
    return failure==name?HAL_ERROR:HAL_OK;
}
bool called(const char* name) {
    return std::find(calls.begin(),calls.end(),name)!=calls.end();
}
void resetFixture() {
    a.ODR=b.ODR=0; b.MODER=(1u<<10)|(1u<<12);
    b.IDR=GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_7;
    e.PR=0; flash.OBR=FLASH_OBR_IWDG_SW; dbg.APB1FZ=0;
    primask=tick=0; fakeDwt={}; fakeCoreDebug={}; SystemCoreClock=72000000u;
    calls.clear(); failure.clear(); dmaRunning=timerRunning=skipDmaStart=activeFixture=lateTick=liveBusOff=lateEstop=lateTps=false; dma=nullptr;
    lateRx.reset(); fifo.clear(); sent.clear(); activeTimer=nullptr; pendingTx=terminalTx=0;
    for(unsigned i=0;i<2;++i){fakeIrqEnabled[i]=true;fakeIrqPending[i]=false;}
}
}
GPIO_TypeDef* GPIOA=&a;
GPIO_TypeDef* GPIOB=&b;
EXTI_TypeDef* EXTI=&e;
RCC_TypeDef* RCC=&rcc;
FLASH_TypeDef* FLASH=&flash;
DBGMCU_TypeDef* DBGMCU=&dbg;
IWDG_TypeDef* IWDG=&iwdg;
void FakeBsrr::operator=(std::uint32_t word) {
    CHECK(activeFixture && primask==1);
    *odr=(*odr & ~(word>>16)) | (word&0xffffu);
    // BSRR直後、IRQ排他中にもFIFO到着・TIM更新フラグは生じる。
    if(lateRx){fifo.push_back(*lateRx);lateRx.reset();}
    if(lateEstop){b.IDR&=~GPIO_PIN_7;lateEstop=false;}
    if(lateTps){b.IDR&=~GPIO_PIN_4;lateTps=false;}
    if(lateTick){activeTimer->flags|=TIM_FLAG_UPDATE;lateTick=false;}
}
void FakeBrr::operator=(std::uint32_t value) {
    CHECK(odr==&b.ODR && value==enables);
    *odr &= ~value;
}
void HAL_GPIO_WritePin(GPIO_TypeDef* p,std::uint16_t pins,GPIO_PinState state) {
    if(p==GPIOB) CHECK(pins==enables && state==GPIO_PIN_RESET);
    if(state==GPIO_PIN_RESET) p->ODR&=~static_cast<std::uint32_t>(pins); else p->ODR|=pins;
}
std::uint32_t HAL_GetTick(){return tick;}
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __set_PRIMASK(std::uint32_t p){primask=p;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*,std::uint32_t){return record("calibrate");}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef* adc,std::uint32_t* buffer,std::uint32_t count){
    CHECK(buffer && count==6); dmaRunning=!skipDmaStart; dma=reinterpret_cast<std::uint16_t*>(buffer);
    adc->DMA_Handle->State=dmaRunning?HAL_DMA_STATE_BUSY:HAL_DMA_STATE_READY;
    if(dmaRunning) adc->DMA_Handle->Instance->CCR|=DMA_CCR_EN;
    return record("dma");
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef* adc){
    CHECK(primask==0);
    dmaRunning=false; adc->DMA_Handle->State=HAL_DMA_STATE_READY;
    __HAL_DMA_DISABLE(adc->DMA_Handle);return record("dma-stop");
}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef* d){
    CHECK(primask==0 && !fakeIrqEnabled[0] && !fakeIrqEnabled[1]);
    CHECK(!(d->Instance->CCR&DMA_CCR_EN) && !d->flags);
    d->State=HAL_DMA_STATE_READY;return record("dma-init");
}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* t){CHECK(dmaRunning && !t->flags);timerRunning=true;return record("timer");}
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef*){timerRunning=false;return record("timer-stop");}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,const CAN_FilterTypeDef*){return record("filter");}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,std::uint32_t){return record("notify");}
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef*,std::uint32_t){return record("notify-off");}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* c){auto s=record("can");c->State=s==HAL_OK?HAL_CAN_STATE_LISTENING:HAL_CAN_STATE_ERROR;return s;}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* c){c->State=HAL_CAN_STATE_READY;return record("can-stop");}
HAL_StatusTypeDef HAL_CAN_DeInit(CAN_HandleTypeDef* c){c->State=HAL_CAN_STATE_RESET;return record("can-deinit");}
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*,std::uint32_t){return fifo.size();}
std::uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef* c){return c->ErrorCode;}
std::uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*){
    unsigned free=0;for(unsigned i=0;i<3;++i) if(!(pendingTx&(1u<<i))) ++free;return free;
}
std::uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*,std::uint32_t mask){return (pendingTx&mask)!=0;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,std::uint32_t mask){
    for(unsigned i=0;i<3;++i) if(pendingTx&mask&(1u<<i)) terminalTx|=1u<<(i*8);
    pendingTx&=~mask;return record("abort");
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,std::uint32_t,CAN_RxHeaderTypeDef* h,std::uint8_t* bytes){
    CHECK(activeFixture && primask==1 && !fifo.empty());
    auto f=fifo.front();fifo.pop_front();h->ExtId=f.id;h->IDE=CAN_ID_EXT;h->RTR=CAN_RTR_DATA;h->DLC=f.dlc;
    std::copy(f.data.begin(),f.data.end(),bytes);return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*,const CAN_TxHeaderTypeDef* header,const std::uint8_t* data,std::uint32_t* mailbox){
    CHECK(activeFixture && primask==1);
    for(unsigned i=0;i<3;++i) if(!(pendingTx&(1u<<i))){
        balancing::CanFrame frame{};
        frame.id=header->ExtId;frame.extended=header->IDE==CAN_ID_EXT;frame.dlc=header->DLC;
        std::copy_n(data,frame.dlc,frame.data.begin());sent.push_back(frame);
        *mailbox=1u<<i;pendingTx|=*mailbox;return HAL_OK;
    }
    return HAL_ERROR;
}
bool __HAL_CAN_GET_FLAG(CAN_HandleTypeDef*,std::uint32_t f){
    return f==CAN_FLAG_BOF ? liveBusOff : (terminalTx&(1u<<(f&31u)))!=0;
}
void __HAL_CAN_CLEAR_FLAG(CAN_HandleTypeDef*,std::uint32_t f){terminalTx&=~(15u<<(f&31u));}
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef*){
    // LSI同期が複数制御周期かかってもTIM2/ADCトリガはまだ開始しない。
    CHECK(!timerRunning && dmaRunning);
    tick += 3;
    return record("watchdog");
}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef*){return record("refresh");}
extern balancing::power::F303PowerTrace balancing_f303_trace;
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*);
int main(int argc,char** argv){
    if(argc==2 && std::string(argv[1])=="logic"){
        using namespace balancing::protocol;
        resetFixture();activeFixture=true;
        constexpr auto cfg=logicBenchConfig(5); // 人工試験期限。実機定数ではない。
        static_assert(cfg.canEnabled && !cfg.application.powerPinsVerified &&
                      !cfg.watchdog.enabled && !cfg.batteryResetFlags);
        ADC_HandleTypeDef adc;TIM_HandleTypeDef timer;CAN_HandleTypeDef can;can.Instance=CAN;
        activeTimer=&timer;
        balancing_f303_capture_reset_flags();
        CHECK(startF303Runtime(cfg,&adc,&timer,&can));
        CHECK(dmaRunning && timerRunning && called("can") && !called("watchdog"));
        auto step=[&]{
            ++tick;DWT->CYCCNT+=72000;
            for(unsigned i=0;i<3;++i) if(pendingTx&(1u<<i)) terminalTx|=3u<<(i*8);
            pendingTx=0;
            dma[0]=40;dma[1]=384;dma[2]=376;
            HAL_ADC_ConvHalfCpltCallback(&adc);HAL_TIM_PeriodElapsedCallback(&timer);
            balancing_f303_poll();
            CHECK((b.ODR&enables)==0 && !called("refresh"));
        };
        step();
        fifo.push_back(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,42}));step();
        for(unsigned i=0;i<110;++i) step();
        unsigned statuses=0,replies=0;
        for(const auto& f:sent){
            if(const auto s=decodePowerStatus(f)){
                CHECK(s->state==WirePowerState::Fault || s->state==WirePowerState::Off);
                ++statuses;
            }
            if(const auto r=decodePowerResult(f)){
                CHECK(r->result==ResultCode::SafetyRejected);
                ++replies;
            }
        }
        CHECK(statuses>=2 && replies==1);
        fifo.push_back(*encodePowerRequest({NodeId::Pi,PowerRequestKind::Off,43}));step();
        fifo.push_back(*encodeEmergencyStop(NodeId::Pi));step();
        b.IDR &= ~GPIO_PIN_7;step();
        b.IDR |= GPIO_PIN_7;step();
        HAL_ADC_ErrorCallback(&adc);step();
        CHECK((b.ODR&enables)==0 && !called("watchdog"));
        std::cout<<"PASS F303 logic-only CAN status, ON rejection, stop and ADC error\n";
        return 0;
    }
    if(argc==2 && std::string(argv[1])=="power-bench"){
        using namespace balancing::protocol;
        // 人工の校正/閾値とGPIOレジスタ。実基板・負荷には接続しない。
        resetFixture();activeFixture=true;
        auto cfg=powerBenchConfig();
        CHECK(cfg.application.controller.manualStartOnly && !cfg.application.powerPinsVerified);
        cfg.application={{true,1.0F,2000,10000,3000,3000,1000,5000},
            {true,{0,4095,0.125F,0},{0,4095,0.125F,0},{0,4095,0.25F,-10},
             40,52,40,54,10,2000,3000},ResetCause::AbnormalOrUnknown,true};
        cfg.canEnabled=true;cfg.txDeadlineMs=5;cfg.watchdog={true,true,32,124};
        cfg.batteryResetFlags=RCC_CSR_PORRSTF|RCC_CSR_PINRSTF;
        cfg=powerBenchConfig(cfg);
        rcc.CSR=*cfg.batteryResetFlags;
        ADC_HandleTypeDef adc;TIM_HandleTypeDef timer;CAN_HandleTypeDef can;can.Instance=CAN;
        activeTimer=&timer;
        balancing_f303_capture_reset_flags();
        CHECK(startF303Runtime(cfg,&adc,&timer,&can));
        auto step=[&](std::uint16_t bus=384){
            ++tick;DWT->CYCCNT+=72000;
            for(unsigned i=0;i<3;++i) if(pendingTx&(1u<<i)) terminalTx|=3u<<(i*8);
            pendingTx=0;
            dma[0]=40;dma[1]=384;dma[2]=bus;
            HAL_ADC_ConvHalfCpltCallback(&adc);
            HAL_TIM_PeriodElapsedCallback(&timer);balancing_f303_poll();
        };
        auto request=[&](PowerRequestKind kind,std::uint16_t id){
            fifo.push_back(*encodePowerRequest({NodeId::Pi,kind,id}));
        };
        for(unsigned i=0;i<10;++i){step(0);CHECK((b.ODR&enables)==0);}
        CHECK(called("watchdog") && called("refresh"));
        request(PowerRequestKind::On,1);step(0);CHECK((b.ODR&enables)==GPIO_PIN_5);
        step();step();step();CHECK((b.ODR&enables)==enables);
        step();CHECK((b.ODR&enables)==GPIO_PIN_6);
        step();step();step();CHECK((b.ODR&enables)==GPIO_PIN_6);
        // ON報告はBUS CHECK完了後。物理導通を証明する試験ではない。
        for(unsigned i=0;i<110;++i)step();
        CHECK(std::any_of(sent.begin(),sent.end(),[](const auto& f){
            const auto s=decodePowerStatus(f);return s&&s->state==WirePowerState::On;
        }));
        b.IDR &= ~GPIO_PIN_7;step();CHECK((b.ODR&enables)==0);
        b.IDR |= GPIO_PIN_7;
        for(unsigned i=0;i<10;++i){step();CHECK((b.ODR&enables)==0);}
        request(PowerRequestKind::On,2);step();CHECK((b.ODR&enables)==GPIO_PIN_5);
        request(PowerRequestKind::Off,3);step();CHECK((b.ODR&enables)==0);
        for(unsigned i=0;i<10;++i){step();CHECK((b.ODR&enables)==0);}
        request(PowerRequestKind::On,4);step();CHECK((b.ODR&enables)==GPIO_PIN_5);
        HAL_ADC_ErrorCallback(&adc);CHECK((b.ODR&enables)==0);
        step();step();CHECK((b.ODR&enables)==0);
        std::cout<<"PASS F303 manual power bench full sequence, no automatic start/restart, OFF and ADC fault\n";
        return 0;
    }
    if(argc==2 && std::string(argv[1])=="approved-bench"){
        using namespace balancing::protocol;
        // 承認済みPowerBench設定そのものを起動経路へ通す。ADC値は12/27の実測相当の人工入力。
        resetFixture();activeFixture=true;
        constexpr auto cfg=approvedPowerBenchConfig();
        static_assert(cfg.application.controller.manualStartOnly &&
                      cfg.batteryResetFlags==(RCC_CSR_PORRSTF|RCC_CSR_PINRSTF|RCC_CSR_V18PWRRSTF));
        static_assert(cfg.application.controller.maxVoltageDifferenceV==2.0F &&
                      cfg.application.monitor.maxAbsCurrentA==5.0F);
        ADC_HandleTypeDef adc;TIM_HandleTypeDef timer;CAN_HandleTypeDef can;can.Instance=CAN;
        activeTimer=&timer;
        rcc.CSR=*cfg.batteryResetFlags;   // 実基板の電源投入で読んだ値
        balancing_f303_capture_reset_flags();
        CHECK(startF303Runtime(cfg,&adc,&timer,&can));
        constexpr std::uint16_t battery=3003;   // 約46.1 V
        auto step=[&](std::uint16_t bus,std::uint16_t imon=0){
            ++tick;DWT->CYCCNT+=72000;
            for(unsigned i=0;i<3;++i) if(pendingTx&(1u<<i)) terminalTx|=3u<<(i*8);
            pendingTx=0;
            dma[0]=imon;dma[1]=battery;dma[2]=bus;
            HAL_ADC_ConvHalfCpltCallback(&adc);
            HAL_TIM_PeriodElapsedCallback(&timer);balancing_f303_poll();
        };
        auto request=[&](PowerRequestKind kind,std::uint16_t id){
            fifo.push_back(*encodePowerRequest({NodeId::Pi,kind,id}));
        };
        auto onReported=[&]{
            const bool on=std::any_of(sent.begin(),sent.end(),[](const auto& f){
                const auto s=decodePowerStatus(f);return s&&s->state==WirePowerState::On;
            });
            return on;
        };
        // 電池接続の起動はOFF。自動投入はしない。
        for(unsigned i=0;i<250;++i){step(0);CHECK((b.ODR&enables)==0);}
        CHECK(std::any_of(sent.begin(),sent.end(),[](const auto& f){
            const auto st=decodePowerStatus(f);return st&&st->state==WirePowerState::Off;
        }));
        CHECK(std::none_of(sent.begin(),sent.end(),[](const auto& f){
            const auto st=decodePowerStatus(f);return st&&st->state!=WirePowerState::Off;
        }));
        for(unsigned i=0;i<10;++i){step(0);CHECK((b.ODR&enables)==0);}
        CHECK(called("watchdog") && called("refresh"));
        // 差が約6 V、および100 Ωで残る約4.2 Vではメインを要求しない。
        request(PowerRequestKind::On,1);step(0);CHECK((b.ODR&enables)==GPIO_PIN_5);
        for(unsigned i=0;i<200;++i)step(2600);
        CHECK((b.ODR&enables)==GPIO_PIN_5);
        for(unsigned i=0;i<200;++i)step(2715);
        CHECK((b.ODR&enables)==GPIO_PIN_5);
        // 44.5 V(差約1.6 V)が50 ms続くと重複区間へ進む。
        unsigned ms=0;
        while((b.ODR&enables)!=enables && ms<100){step(2884);++ms;}
        CHECK((b.ODR&enables)==enables && ms>=50);
        for(unsigned i=0;i<300;++i)step(battery);
        CHECK((b.ODR&enables)==GPIO_PIN_6 && onReported());
        // 診断記録はメイン要求から64周期後に固定し、投入の瞬間を残す。
        CHECK(balancing_f303_trace.frozen && balancing_f303_trace.count==F303PowerTrace::kSize);
        // ON中のCAN OFFは両出力を切り、FAULTではなくOFFを報告する。
        auto lastState=[&]{
            std::optional<WirePowerState> state;
            for(const auto& f:sent) if(const auto st=decodePowerStatus(f)) state=st->state;
            return state;
        };
        request(PowerRequestKind::Off,7);HAL_CAN_RxFifo0MsgPendingCallback(&can);
        for(unsigned i=0;i<3;++i)step(battery);
        CHECK((b.ODR&enables)==0);
        CHECK(lastState()==WirePowerState::Off);
        request(PowerRequestKind::On,8);for(unsigned i=0;i<400;++i)step(battery);
        CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
        // 実機同様、OFFの周期でバスが約38 V、下限34 V未満まで下がってもOFF。
        for(const std::uint16_t dropped:{std::uint16_t{2470},std::uint16_t{1900}}){
            request(PowerRequestKind::Off,20);HAL_CAN_RxFifo0MsgPendingCallback(&can);
            step(dropped);for(unsigned i=0;i<3;++i)step(0);
            CHECK((b.ODR&enables)==0 && lastState()==WirePowerState::Off);
            request(PowerRequestKind::On,21);for(unsigned i=0;i<400;++i)step(battery);
            CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
            b.IDR&=~GPIO_PIN_7;step(dropped);for(unsigned i=0;i<3;++i)step(0);
            CHECK((b.ODR&enables)==0 && lastState()==WirePowerState::Off);
            b.IDR|=GPIO_PIN_7;step(0);
            request(PowerRequestKind::On,22);for(unsigned i=0;i<400;++i)step(battery);
            CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
        }
        // 停止要求のない同じ低下は、従来どおりFAULT。
        step(2470);for(unsigned i=0;i<3;++i)step(0);
        CHECK((b.ODR&enables)==0 && lastState()==WirePowerState::Fault);
        request(PowerRequestKind::On,23);for(unsigned i=0;i<400;++i)step(battery);
        CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
        // 出力適用の途中でOFFが届いても、非常停止扱いにせずOFF。
        auto reOn=[&](std::uint16_t id){
            request(PowerRequestKind::On,id);for(unsigned i=0;i<400;++i)step(battery);
            CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
        };
        auto settle=[&]{for(unsigned i=0;i<3;++i)step(battery);CHECK((b.ODR&enables)==0);};
        lateRx=*encodePowerRequest({NodeId::Pi,PowerRequestKind::Off,9});
        step(battery);CHECK((b.ODR&enables)==0);settle();
        CHECK(lastState()==WirePowerState::Off);
        reOn(10);
        // 同じ時点の物理非常停止もOFF。解除しても自動投入しない。
        lateEstop=true;step(battery);CHECK((b.ODR&enables)==0);settle();
        CHECK(lastState()==WirePowerState::Off);
        b.IDR|=GPIO_PIN_7;settle();CHECK(lastState()==WirePowerState::Off);
        reOn(11);
        // TPS異常やCAN非常停止が重なる場合は、従来どおりFAULT。
        lateRx=*encodePowerRequest({NodeId::Pi,PowerRequestKind::Off,12});lateTps=true;
        step(battery);b.IDR|=GPIO_PIN_4;settle();
        CHECK(lastState()==WirePowerState::Fault);
        reOn(13);
        lateRx=*encodeEmergencyStop(NodeId::Pi);
        step(battery);settle();CHECK(lastState()==WirePowerState::Fault);
        reOn(14);
        lateRx=*encodeEmergencyStop(NodeId::Pi);lateEstop=true;
        step(battery);b.IDR|=GPIO_PIN_7;settle();CHECK(lastState()==WirePowerState::Fault);
        // 後続の記録確認用に、もう一度ONからFAULTへ。
        reOn(15);lateRx=*encodeEmergencyStop(NodeId::Pi);step(battery);settle();
        // FAULTへ変わった周期は固定後でも残り、適用拒否(完了なし)と判別できる。
        {
            const auto& last=balancing_f303_trace.faultWindow[F303PowerTrace::kWindow-1];
            CHECK(last.flags&TraceFault);
        }
        request(PowerRequestKind::On,10);for(unsigned i=0;i<400;++i)step(battery);
        CHECK((b.ODR&enables)==GPIO_PIN_6 && lastState()==WirePowerState::On);
        // 111 count(約4.97 A)は維持、112 count(約5.02 A)は2サンプル目で遮断。
        for(unsigned i=0;i<20;++i)step(battery,111);
        CHECK((b.ODR&enables)==GPIO_PIN_6);
        step(battery,112);CHECK((b.ODR&enables)==GPIO_PIN_6);
        step(battery,112);CHECK((b.ODR&enables)==0);
        // 再投入で記録を再開し、TPS異常の入力を原因として残して固定する。
        for(unsigned i=0;i<10;++i)step(0);
        request(PowerRequestKind::On,3);step(0);CHECK((b.ODR&enables)==GPIO_PIN_5);
        CHECK(!balancing_f303_trace.frozen);
        for(unsigned i=0;i<5;++i)step(100);
        b.IDR &= ~GPIO_PIN_4;step(200);CHECK((b.ODR&enables)==0);
        b.IDR |= GPIO_PIN_4;step(150);step(140);
        {
            const auto& tr=balancing_f303_trace;
            CHECK(tr.frozen && tr.count>=3);
            const auto& fault=tr.entries[(tr.next+F303PowerTrace::kSize-2)%F303PowerTrace::kSize];
            CHECK((fault.flags&TraceFault) && (fault.flags&TraceHardwareFault));
            CHECK(fault.driveBusCount==200 && (fault.unsafe&(TraceTpsT|TraceTpsI)));
        }
        // バスが30 V相当で止まれば、期限内にメインを要求せず遮断する。
        for(unsigned i=0;i<10;++i)step(0);
        request(PowerRequestKind::On,2);step(0);CHECK((b.ODR&enables)==GPIO_PIN_5);
        for(unsigned i=0;i<1990;++i){step(1944);CHECK((b.ODR&enables)==GPIO_PIN_5);}
        for(unsigned i=0;i<20;++i)step(1944);
        CHECK((b.ODR&enables)==0);
        std::cout<<"PASS F303 approved power bench config: difference gate, current limit, precharge timeout\n";
        return 0;
    }
    if(argc==2 && std::string(argv[1])=="active"){
        using namespace balancing::protocol;
        // 全値は既存SILの人工fixture。製品設定は空のまま。
        resetFixture();activeFixture=true;
        F303RuntimeConfig cfg{};
        cfg.application={{true,1.0F,2000,10000,3000,3000,1000,5000},
            {true,{0,4095,0.125F,0},{0,4095,0.125F,0},{0,4095,0.25F,-10},
             40,52,40,54,10,2000,3000},ResetCause::AbnormalOrUnknown,true};
        cfg.canEnabled=true;cfg.txDeadlineMs=5;cfg.watchdog={true,true,32,124};
        ADC_HandleTypeDef adc;TIM_HandleTypeDef timer;CAN_HandleTypeDef can;can.Instance=CAN;
        activeTimer=&timer;
        balancing_f303_capture_reset_flags();
        CHECK(startF303Runtime(cfg,&adc,&timer,&can));
        const auto on=*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,1});
        auto step=[&](bool sample=true,std::uint32_t elapsed=1000){
            tick+=elapsed/1000;DWT->CYCCNT+=72u*elapsed;
            for(unsigned i=0;i<3;++i) if(pendingTx&(1u<<i)) terminalTx|=3u<<(i*8);
            pendingTx=0;
            if(sample){dma[0]=40;dma[1]=384;dma[2]=0;HAL_ADC_ConvHalfCpltCallback(&adc);}
            timer.flags=0;HAL_TIM_PeriodElapsedCallback(&timer);balancing_f303_poll();
        };
        fifo.push_back(on);step();
        CHECK((b.ODR&enables)==GPIO_PIN_5);
        // 通常ONのFIFO到着と単一UIFは即FAULTにしない。
        lateRx=on;lateTick=true;step();
        CHECK((b.ODR&enables)==GPIO_PIN_5 && fifo.empty());
        step();CHECK((b.ODR&enables)==GPIO_PIN_5);
        // 実際のADCエラーは即OFF。復旧失敗後に再試行しても自動ONしない。
        HAL_ADC_ErrorCallback(&adc);CHECK((b.ODR&enables)==0);
        failure="dma-init";step(false);
        CHECK(!fakeIrqEnabled[0] && !fakeIrqEnabled[1] && (b.ODR&enables)==0);
        failure.clear();step(false,100000);
        CHECK(fakeIrqEnabled[0] && fakeIrqEnabled[1] && (b.ODR&enables)==0);
        step();CHECK((b.ODR&enables)==0);
        fifo.push_back(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,2}));step();
        CHECK((b.ODR&enables)==GPIO_PIN_5);
        // Bus-OffはIRQで即OFF。復旧・旧ONの破棄後も明示ONまでOFFを保持。
        liveBusOff=true; can.ErrorCode=HAL_CAN_ERROR_BOF;
        HAL_CAN_ErrorCallback(&can); CHECK((b.ODR&enables)==0);
        fifo.push_back(on);step();CHECK((b.ODR&enables)==0);
        liveBusOff=false;step();step();CHECK((b.ODR&enables)==0);
        fifo.push_back(*encodePowerRequest({NodeId::Pi,PowerRequestKind::On,3}));step();
        CHECK((b.ODR&enables)==GPIO_PIN_5);
        // 出力書込み中の明示停止は即OFF、次周期にも残る。
        lateRx=*encodeEmergencyStop(NodeId::Pi);step();
        CHECK((b.ODR&enables)==0);step();CHECK((b.ODR&enables)==0);
        // HAL_CAN_ErrorCallbackはsticky RX_FOV0を消費して二重計上を防ぐ。
        can.ErrorCode=HAL_CAN_ERROR_RX_FOV0;
        HAL_CAN_ErrorCallback(&can);
        CHECK((can.ErrorCode & HAL_CAN_ERROR_RX_FOV0)==0);
        std::cout<<"PASS F303 active bridge recovery, normal RX/UIF and immediate stop\n";
        return 0;
    }
    resetFixture();
    {
        F303Clock clock;
        DWT->CTRL=DWT_CTRL_NOCYCCNT_Msk;
        CHECK(!clock.start());
        DWT->CTRL=0;
        SystemCoreClock=72000001;
        CHECK(!clock.start());
        SystemCoreClock=72000000;
        DWT->CYCCNT=0xffff0000u;
        CHECK(clock.start() && (DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk));
        // HAL tickを停止したままDMA取得・制御を別時刻にする。CYCCNTも周回する。
        DWT->CYCCNT+=72u*20u;
        const auto adc1=clock.sample();
        DWT->CYCCNT+=72u*100u;
        const auto cycle1=clock.sample();
        DWT->CYCCNT+=72u*900u;
        primask=1;
        const auto adc2=clock.sample();
        CHECK(primask==1);
        primask=0;
        DWT->CYCCNT+=72u*100u;
        const auto cycle2=clock.sample();
        CHECK(primask==0 && tick==0);
        CHECK(adc1==20 && cycle1==120 && adc2==1020 && cycle2==1120);
        // SysTickが遅れて進んでもDWTの時刻には影響しない。
        tick=500;
        DWT->CYCCNT+=72u*1000u;
        CHECK(clock.sample()==2120);
    }
    // 人工設定は周辺起動経路だけを確認。実機閾値・期限として採用しない。
    F303RuntimeConfig cfg{};
    cfg.canEnabled=true; cfg.txDeadlineMs=5; cfg.watchdog={true,true,32,124};
    for(const auto* fail : {"", "filter", "calibrate", "dma", "notify", "can", "timer", "watchdog"}) {
        resetFixture(); failure=fail; b.ODR=enables;
        ADC_HandleTypeDef adc; TIM_HandleTypeDef timer; CAN_HandleTypeDef can; can.Instance=CAN;
        timer.flags=TIM_FLAG_UPDATE;
        alignas(4) std::uint16_t samples[6]{};
        F303CanPort port; F303Watchdog w; w.captureResetFlags();
        const auto ok=startF303Peripherals(cfg,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),port,w);
        CHECK(ok==failure.empty() && b.ODR==0);
        if(ok){
            CHECK(dmaRunning && timerRunning && can.State==HAL_CAN_STATE_LISTENING);
            CHECK(w.state()==F303WatchdogState::Started);
            CHECK(calls.back()=="timer" && calls[14]=="calibrate" && calls[15]=="dma");
            CHECK(std::find(calls.begin(),calls.end(),"watchdog")<std::find(calls.begin(),calls.end(),"timer"));
            CHECK(std::find(calls.begin(),calls.end(),"can")<std::find(calls.begin(),calls.end(),"timer"));
        }else{
            CHECK(!dmaRunning && !timerRunning && can.State!=HAL_CAN_STATE_LISTENING);
            if(failure!="watchdog" && failure!="timer") CHECK(!called("watchdog"));
            if(failure=="watchdog") CHECK(!called("timer"));
            if(failure=="timer" || failure=="watchdog") CHECK(called("can-deinit"));
        }
    }
    resetFixture();
    {
        ADC_HandleTypeDef adc; TIM_HandleTypeDef timer; CAN_HandleTypeDef can;can.Instance=CAN;
        alignas(4) std::uint16_t samples[6]{};
        F303CanPort p; F303Watchdog w; w.captureResetFlags();
        auto invalid=cfg; invalid.application.powerPinsVerified=true;
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        invalid=cfg; invalid.txDeadlineMs=1;
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        invalid=cfg; invalid.txDeadlineMs=0;
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        CHECK(calls.empty());
        invalid=cfg;
        invalid.application={{true,1.0F,2000,10000,3000,3000,1000,5000},
            {true,{0,4095,0.125F,0},{0,4095,0.125F,0},{0,4095,0.25F,-10},
             40,52,60,70,10,2000,3000},ResetCause::AbnormalOrUnknown,true};
        // バッテリー範囲とBUS READYの範囲が両立しない。
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        CHECK(calls.empty());
        invalid.application.monitor.minOnBusV=40;
        invalid.application.monitor.battery.scale=0;
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        CHECK(calls.empty());
    }
    // 停止失敗・DMA初期化失敗・HALが成功でもDMA未開始の場合は復旧しない。
    for(const auto* fail: {"","dma-stop","dma-init","dma","hidden-dma-start"}) {
        resetFixture();
        ADC_HandleTypeDef adc;
        alignas(4) std::uint16_t samples[6]{};
        adc.flags=ADC_FLAG_OVR|ADC_FLAG_EOC;
        adc.State=0x100; adc.ErrorCode=1; adc.dma.flags=7;
        fakeIrqPending[0]=fakeIrqPending[1]=true;
        failure=fail; skipDmaStart=failure=="hidden-dma-start";
        const bool ok=restartF303Adc(adc,reinterpret_cast<std::uint32_t*>(samples));
        CHECK(ok==failure.empty() && !fakeIrqEnabled[0] && !fakeIrqEnabled[1]);
        if(ok){
            CHECK(dmaRunning && !adc.flags && !adc.ErrorCode && !adc.dma.flags);
            CHECK(!fakeIrqPending[0] && !fakeIrqPending[1]);
            CHECK(calls==std::vector<std::string>({"dma-stop","dma-init","dma"}));
        }
        if(failure=="hidden-dma-start") CHECK(!dmaRunning && calls.back()=="dma-stop");
    }
    // 実際のCブリッジを空の製品設定で起動。送信/更新を呼ばずOFF保持する。
    resetFixture();
    ADC_HandleTypeDef adc; TIM_HandleTypeDef timer; CAN_HandleTypeDef can;can.Instance=CAN;
    balancing_f303_capture_reset_flags();
    CHECK(balancing_f303_start(&adc,&timer,&can));
    CHECK(dmaRunning && timerRunning && !called("can") && !called("watchdog"));
    const auto count=calls.size();
    CHECK(!balancing_f303_start(&adc,&timer,&can) && calls.size()==count);
    balancing_f303_poll(); // タイマ通知なし
    DWT->CYCCNT+=72000; // SysTickを進めずADC完了
    dma[0]=40;dma[1]=384;dma[2]=376;
    HAL_ADC_ConvHalfCpltCallback(&adc); HAL_TIM_PeriodElapsedCallback(&timer);
    balancing_f303_poll();
    CHECK(b.ODR==0 && !called("refresh"));
    // 模擬ODRをHighにして、ADC IRQより先にDMA完了が来た場合の即時OFFを検証。
    b.ODR=enables;
    adc.flags=ADC_FLAG_OVR;
    HAL_ADC_ConvHalfCpltCallback(&adc);
    CHECK(b.ODR==0);
    adc.flags=0;
    b.ODR=enables;
    HAL_ADC_ErrorCallback(&adc);
    CHECK(b.ODR==0);
    failure="dma-init";
    DWT->CYCCNT+=72000; HAL_TIM_PeriodElapsedCallback(&timer); balancing_f303_poll();
    CHECK(b.ODR==0 && !called("refresh") && called("dma-init"));
    CHECK(!fakeIrqEnabled[0] && !fakeIrqEnabled[1]);
    // 連続異常時に毎周期HAL再初期化しない。失敗中は旧DMA callbackも無効。
    const auto attempts=std::count(calls.begin(),calls.end(),"dma-init");
    DWT->CYCCNT+=72000; HAL_TIM_PeriodElapsedCallback(&timer); balancing_f303_poll();
    CHECK(std::count(calls.begin(),calls.end(),"dma-init")==attempts);
    failure.clear();
    DWT->CYCCNT+=7200000; HAL_TIM_PeriodElapsedCallback(&timer); balancing_f303_poll();
    CHECK(dmaRunning && fakeIrqEnabled[0] && fakeIrqEnabled[1] && b.ODR==0);
    // 新しいDMA観測を受けても空の製品設定で自動投入しない。
    HAL_ADC_ConvHalfCpltCallback(&adc);
    DWT->CYCCNT+=72000; HAL_TIM_PeriodElapsedCallback(&timer); balancing_f303_poll();
    CHECK(b.ODR==0 && !called("refresh"));
    std::cout<<"PASS F303 startup ordering, cleanup, disabled default bridge and one-shot startup\n";
}
