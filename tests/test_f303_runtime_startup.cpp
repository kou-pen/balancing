#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303Clock.hpp"
#include "balancing/power/F303BoardGpio.hpp"
#include "balancing_f303_bridge.h"
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <algorithm>

using namespace balancing::power;
#define CHECK(x) do { if (!(x)) { std::cerr << "line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef*);
extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef*);
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef*);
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
bool dmaRunning{},timerRunning{};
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
    calls.clear(); failure.clear(); dmaRunning=timerRunning=false; dma=nullptr;
}
}
GPIO_TypeDef* GPIOA=&a;
GPIO_TypeDef* GPIOB=&b;
EXTI_TypeDef* EXTI=&e;
RCC_TypeDef* RCC=&rcc;
FLASH_TypeDef* FLASH=&flash;
DBGMCU_TypeDef* DBGMCU=&dbg;
IWDG_TypeDef* IWDG=&iwdg;
void FakeBsrr::operator=(std::uint32_t) { CHECK(false); } // この起動試験では能動要求なし
void HAL_GPIO_WritePin(GPIO_TypeDef* p,std::uint16_t pins,GPIO_PinState state) {
    if(p==GPIOB) CHECK(pins==enables && state==GPIO_PIN_RESET);
    if(state==GPIO_PIN_RESET) p->ODR&=~static_cast<std::uint32_t>(pins); else p->ODR|=pins;
}
std::uint32_t HAL_GetTick(){return tick;}
std::uint32_t __get_PRIMASK(){return primask;}
void __disable_irq(){primask=1;}
void __set_PRIMASK(std::uint32_t p){primask=p;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*,std::uint32_t){return record("calibrate");}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef*,std::uint32_t* buffer,std::uint32_t count){
    CHECK(buffer && count==6); dmaRunning=true; dma=reinterpret_cast<std::uint16_t*>(buffer);
    return record("dma");
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef*){dmaRunning=false;return record("dma-stop");}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef* t){CHECK(dmaRunning && !t->flags);timerRunning=true;return record("timer");}
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef*){timerRunning=false;return record("timer-stop");}
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*,const CAN_FilterTypeDef*){return record("filter");}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*,std::uint32_t){return record("notify");}
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef*,std::uint32_t){return record("notify-off");}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* c){auto s=record("can");c->State=s==HAL_OK?HAL_CAN_STATE_LISTENING:HAL_CAN_STATE_ERROR;return s;}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* c){c->State=HAL_CAN_STATE_READY;return record("can-stop");}
HAL_StatusTypeDef HAL_CAN_DeInit(CAN_HandleTypeDef* c){c->State=HAL_CAN_STATE_RESET;return record("can-deinit");}
std::uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*,std::uint32_t){return 0;}
std::uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef* c){return c->ErrorCode;}
std::uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*){return 3;}
std::uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef*,std::uint32_t){return 0;}
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef*,std::uint32_t){return record("abort");}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*,std::uint32_t,CAN_RxHeaderTypeDef*,std::uint8_t*){CHECK(false);return HAL_ERROR;}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*,const CAN_TxHeaderTypeDef*,const std::uint8_t*,std::uint32_t*){CHECK(false);return HAL_ERROR;}
bool __HAL_CAN_GET_FLAG(CAN_HandleTypeDef*,std::uint32_t){return false;}
void __HAL_CAN_CLEAR_FLAG(CAN_HandleTypeDef*,std::uint32_t){}
HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef*){
    // LSI同期が複数制御周期かかってもTIM2/ADCトリガはまだ開始しない。
    CHECK(!timerRunning && dmaRunning);
    tick += 3;
    return record("watchdog");
}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef*){return record("refresh");}
int main(){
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
        invalid=cfg; invalid.txDeadlineMs=0;
        CHECK(!startF303Peripherals(invalid,adc,timer,can,reinterpret_cast<std::uint32_t*>(samples),p,w));
        CHECK(calls.empty());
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
    DWT->CYCCNT+=72000; HAL_TIM_PeriodElapsedCallback(&timer); balancing_f303_poll();
    CHECK(b.ODR==0 && !called("refresh"));
    std::cout<<"PASS F303 startup ordering, cleanup, disabled default bridge and one-shot startup\n";
}
