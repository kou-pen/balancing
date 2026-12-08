#include "balancing_f303_bridge.h"
#include "balancing/power/application.hpp"
#include <cstdint>
#include <limits>

namespace {
using balancing::power::Application;
using balancing::power::CycleInput;

// 実回路の極性・定数・成立確認が未検証。既定設定を変更せず、論理FAULT保持のみ評価。
Application application{};
ADC_HandleTypeDef* adcHandle{};
TIM_HandleTypeDef* timerHandle{};
// 3チャネル×2組。半転送/全転送IRQで完成した組だけを取得する。
alignas(4) volatile std::uint16_t dmaSamples[6]{};
volatile std::uint16_t observed[3]{};
volatile std::uint32_t observedMs{};
volatile bool observedValid{};
volatile bool inputError{};
volatile std::uint32_t pendingTicks{};
std::uint32_t lastMs{};
std::uint64_t elapsedMs{};

// IRQから呼ぶ。取得時刻を保存し、poll時刻で再刻印しない。
void capture(unsigned offset) noexcept {
    if (inputError) return;
    for (unsigned i = 0; i < 3; ++i) observed[i] = dmaSamples[offset + i];
    observedMs = HAL_GetTick();
    observedValid = true;
}
}

extern "C" bool balancing_f303_start(ADC_HandleTypeDef* adc, TIM_HandleTypeDef* timer) {
    if (!adc || !timer || adc->Instance != ADC1 || timer->Instance != TIM2) return false;
    adcHandle = adc;
    timerHandle = timer;
    lastMs = HAL_GetTick();
    if (HAL_ADCEx_Calibration_Start(adc, ADC_SINGLE_ENDED) != HAL_OK) return false;
    // ADCを先に待受け状態にし、TIM2 TRGOからのみ変換する。
    if (HAL_ADC_Start_DMA(adc, reinterpret_cast<std::uint32_t*>(
            const_cast<std::uint16_t*>(dmaSamples)), 6) != HAL_OK) return false;
    __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(timer) != HAL_OK) {
        HAL_ADC_Stop_DMA(adc);
        return false;
    }
    return true;
}

extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) capture(0);
}
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) capture(3);
}
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) {
        inputError = true;
        observedValid = false;
    }
}
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* timer) {
    if (timer == timerHandle && pendingTicks != std::numeric_limits<std::uint32_t>::max())
        ++pendingTicks; // 滞留周期を追いつき実行せずApplicationへ通知数を渡す。
}

extern "C" void balancing_f303_poll(void) {
    // Cortex-M4単一コアでIRQ更新とスナップショットを排他する。
    const auto primask = __get_PRIMASK();
    __disable_irq();
    const auto ticks = pendingTicks;
    pendingTicks = 0;
    const std::uint32_t now = HAL_GetTick();
    const std::uint32_t stamp = observedMs;
    const bool valid = observedValid && !inputError;
    const std::uint16_t imon = observed[0], vbat = observed[1], drive = observed[2];
    __set_PRIMASK(primask);
    // HAL tickの32bitラップを同一の単調時刻へ拡張。1ms分解能であり実機周期計測ではない。
    elapsedMs += static_cast<std::uint32_t>(now - lastMs);
    lastMs = now;
    if (!ticks) return;
    CycleInput input{};
    input.pendingTicks = ticks;
    input.nowUs = elapsedMs * 1000ULL;
    const auto age = static_cast<std::uint32_t>(now - stamp);
    input.adc = {valid && age <= elapsedMs, vbat, drive, imon,
                 age <= elapsedMs ? (elapsedMs - age) * 1000ULL : 0ULL};
    // 極性未確認なのでestop/hardwareFault/mainConfirmedは既定の保守値。
    // 出力適用関数はnullptrのまま。実GPIO/送信/IWDGへ接続しない。
    (void)application.runCycle(input, nullptr, nullptr);
}
