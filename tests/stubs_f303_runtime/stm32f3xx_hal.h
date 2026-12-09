#pragma once
// 実F303の起動経路をホストで試験する。全周辺は人工レジスタ。
#include "../stubs_f303_can/stm32f3xx_hal.h"
#include "../stubs_f303_gpio/stm32f3xx_hal.h"
// Cortex-M4のDWTを模擬。SysTickとは独立に進める。
struct FakeDwt { std::uint32_t CTRL{},CYCCNT{}; };
struct FakeCoreDebug { std::uint32_t DEMCR{}; };
inline FakeDwt fakeDwt{};
inline FakeCoreDebug fakeCoreDebug{};
inline FakeDwt* DWT=&fakeDwt;
inline FakeCoreDebug* CoreDebug=&fakeCoreDebug;
inline std::uint32_t SystemCoreClock=72000000u;
constexpr std::uint32_t DWT_CTRL_NOCYCCNT_Msk=1u<<25,
    DWT_CTRL_CYCCNTENA_Msk=1u, CoreDebug_DEMCR_TRCENA_Msk=1u<<24;
inline int adc1Token, tim2Token, canToken;
inline void* ADC1=&adc1Token;
inline void* TIM2=&tim2Token;
inline void* CAN=&canToken;
enum IRQn_Type { ADC1_2_IRQn=0,DMA1_Channel1_IRQn=1 };
inline bool fakeIrqEnabled[2]{true,true};
inline bool fakeIrqPending[2]{};
inline void HAL_NVIC_DisableIRQ(IRQn_Type irq){fakeIrqEnabled[irq]=false;}
inline void HAL_NVIC_EnableIRQ(IRQn_Type irq){fakeIrqEnabled[irq]=true;}
inline void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq){fakeIrqPending[irq]=false;}
inline void __DSB(){}
inline void __ISB(){}
struct FakeDmaChannel { std::uint32_t CCR{}; };
enum HAL_DMA_StateTypeDef { HAL_DMA_STATE_READY,HAL_DMA_STATE_BUSY };
constexpr std::uint32_t DMA_CCR_EN=1;
struct DMA_HandleTypeDef {
    FakeDmaChannel channel{};
    FakeDmaChannel* Instance{&channel};
    HAL_DMA_StateTypeDef State{HAL_DMA_STATE_READY};
    std::uint32_t flags{};
};
constexpr std::uint32_t HAL_ADC_STATE_READY=1,HAL_ADC_ERROR_NONE=0;
struct ADC_HandleTypeDef {
    void* Instance{ADC1};
    std::uint32_t flags{},State{},ErrorCode{};
    DMA_HandleTypeDef dma{};
    DMA_HandleTypeDef* DMA_Handle{&dma};
};
inline void __HAL_DMA_DISABLE(DMA_HandleTypeDef* d){d->Instance->CCR&=~DMA_CCR_EN;}
inline std::uint32_t __HAL_DMA_GET_GI_FLAG_INDEX(DMA_HandleTypeDef*){return 1;}
inline void __HAL_DMA_CLEAR_FLAG(DMA_HandleTypeDef* d,std::uint32_t){d->flags=0;}
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef*);
constexpr std::uint32_t ADC_FLAG_OVR=1u<<4,ADC_FLAG_EOC=1u<<2,ADC_FLAG_EOS=1u<<3;
inline void __HAL_ADC_CLEAR_FLAG(ADC_HandleTypeDef* a,std::uint32_t f){a->flags&=~f;}
inline bool __HAL_ADC_GET_FLAG(ADC_HandleTypeDef* a,std::uint32_t f){return (a->flags&f)!=0;}
struct TIM_HandleTypeDef { void* Instance{TIM2}; std::uint32_t flags{}; };
constexpr std::uint32_t ADC_SINGLE_ENDED=0, TIM_FLAG_UPDATE=1;
inline void __HAL_TIM_CLEAR_FLAG(TIM_HandleTypeDef* t,std::uint32_t f){t->flags&=~f;}
inline bool __HAL_TIM_GET_FLAG(TIM_HandleTypeDef* t,std::uint32_t f){return (t->flags&f)!=0;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef*,std::uint32_t);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef*,std::uint32_t*,std::uint32_t);
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef*);
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef*);
HAL_StatusTypeDef HAL_TIM_Base_Stop_IT(TIM_HandleTypeDef*);
