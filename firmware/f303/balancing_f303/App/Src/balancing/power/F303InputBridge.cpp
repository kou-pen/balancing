#include "balancing_f303_bridge.h"
#include "balancing/power/F303CanCycle.hpp"
#include "balancing/power/F303Watchdog.hpp"
#include "balancing/power/F303BoardGpio.hpp"
#include <cstdint>
#include <limits>

namespace {
using balancing::power::Application;
using balancing::power::CycleInput;

// 回路の極性は照合済み。実装・導通確認・定数は未検証なので投入禁止を維持。
Application application{};
balancing::power::F303BoardGpio boardGpio{};
bool applyOffOnly(void*, const balancing::power::BoardOutput& output) noexcept {
    return boardGpio.applyOffOnly(output);
}
balancing::power::F303Watchdog watchdog{};
constexpr balancing::power::F303WatchdogConfig watchdogConfig{}; // 実機承認まで無効
balancing::power::F303CanPort canPort{};
CAN_HandleTypeDef* canHandle{};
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

extern "C" void balancing_f303_capture_reset_flags(void) {
    watchdog.captureResetFlags();
}

extern "C" bool balancing_f303_start(ADC_HandleTypeDef* adc, TIM_HandleTypeDef* timer,
                                     CAN_HandleTypeDef* can) {
    if (!adc || !timer || !can || adc->Instance != ADC1 || timer->Instance != TIM2 ||
        can->Instance != CAN) return false;
    // 既定起動はフィルタ設定のみ。物理CANの開始と能動GPIO出力は実機確認後。
    if (!canPort.configure(*can)) return false;
    canHandle = can;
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
    // IWDG開始は周辺起動後に一度だけ判断。既定では無効。
    // HW自動開始が設定されていた場合は無効と見なさず起動を失敗させる。
    if (watchdog.start(watchdogConfig) == balancing::power::F303WatchdogState::Failed) {
        HAL_TIM_Base_Stop_IT(timer);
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

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* can) {
    if (can != canHandle) return;
    // SCEとRX IRQは優先度が異なるため、受信バッチと欠落フラグの更新を排他。
    const auto primask = __get_PRIMASK();
    __disable_irq();
    canPort.capture();
    __set_PRIMASK(primask);
}
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* can) {
    if (can != canHandle) return;
    const auto primask = __get_PRIMASK();
    __disable_irq();
    if (HAL_CAN_GetError(can) & (HAL_CAN_ERROR_RX_FOV0 | HAL_CAN_ERROR_BOF))
        canPort.markRxLost();
    __set_PRIMASK(primask);
}

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pins) {
    boardGpio.captureFalling(pins);
}

extern "C" void balancing_f303_poll(void) {
    // Cortex-M4単一コアでIRQ更新とスナップショットを排他する。
    const auto primask = __get_PRIMASK();
    __disable_irq();
    const auto ticks = pendingTicks;
    pendingTicks = 0;
    // 周期がない間に停止パルスを消費しない。
    const auto gpio = ticks ? boardGpio.takeInputs() : balancing::power::F303GpioInputs{};
    const std::uint32_t now = HAL_GetTick();
    const std::uint32_t stamp = observedMs;
    const bool valid = observedValid && !inputError;
    const std::uint16_t imon = observed[0], vbat = observed[1], drive = observed[2];
    __set_PRIMASK(primask);
    // HAL tickの32bitラップを同一の単調時刻へ拡張。1ms分解能であり実機周期計測ではない。
    elapsedMs += static_cast<std::uint32_t>(now - lastMs);
    lastMs = now;
    // TX終端と期限はタイマ通知がない主ループでも回収する。
    if (!ticks) {
        const auto saved = __get_PRIMASK();
        __disable_irq();
        (void)canPort.serviceTx();
        __set_PRIMASK(saved);
        return;
    }
    CycleInput input{};
    input.pendingTicks = ticks;
    input.nowUs = elapsedMs * 1000ULL;
    const auto age = static_cast<std::uint32_t>(now - stamp);
    input.adc = {valid && age <= elapsedMs, vbat, drive, imon,
                 age <= elapsedMs ? (elapsedMs - age) * 1000ULL : 0ULL};
    input.estopOk = gpio.estopOk;
    input.hardwareFault = gpio.hardwareFault;
    input.shutdownPending = !gpio.estopOk || gpio.hardwareFault;
    // BRAKE_ACTIVEは観測のみ。主電源導通とは無関係で、mainConfirmedはfalseのまま。
    // OFF専用適用を接続。CAN開始と送信許可、IWDG有効化は未接続。
    const auto result = balancing::power::runF303CanCycle(application, canPort, input, applyOffOnly, nullptr, nullptr);
    // 実GPIOの適用・最終確認は未接続。許可関数もnullptrなので更新しない。
    (void)watchdog.refreshAfterCycle(result.cycle, input.nowUs, nullptr, nullptr);
}
