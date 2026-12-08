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
struct ADC_HandleTypeDef { void* Instance{ADC1}; std::uint32_t flags{}; };
constexpr std::uint32_t ADC_FLAG_OVR=1u<<4;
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
