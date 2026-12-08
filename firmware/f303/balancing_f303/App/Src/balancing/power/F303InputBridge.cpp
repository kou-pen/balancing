#include "balancing_f303_bridge.h"
#include "balancing/power/F303CanCycle.hpp"
#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303BoardGpio.hpp"
#include <cstdint>
#include <limits>

namespace {
using balancing::power::Application;
using balancing::power::CycleInput;

// 実機設定はここに集約する。推定値・人工試験値を設定しない。
constexpr balancing::power::F303RuntimeConfig runtimeConfig{};
std::optional<Application> application;
balancing::power::F303BoardGpio boardGpio{runtimeConfig.application.powerPinsVerified};
balancing::power::F303Watchdog watchdog{};
bool startupAttempted{};
bool runtimeStarted{};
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

// いずれも短いIRQ排他内から呼ぶ。新規周期に古い結果を適用しない。
bool cycleCurrent() noexcept {
    return runtimeStarted && pendingTicks == 0 && timerHandle &&
           !__HAL_TIM_GET_FLAG(timerHandle, TIM_FLAG_UPDATE);
}
bool activeCommitAllowed(void*) noexcept {
    return cycleCurrent() && !inputError && adcHandle &&
           !__HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR) && canHandle &&
           canHandle->State == HAL_CAN_STATE_LISTENING &&
           watchdog.state() == balancing::power::F303WatchdogState::Started &&
           !canPort.blocksCommit();
}
bool applyBoard(void* context, const balancing::power::BoardOutput& output) noexcept {
    if (!context || !boardGpio.apply(output, activeCommitAllowed, nullptr)) return false;
    *static_cast<balancing::power::BoardOutput*>(context) = output;
    return true;
}
bool completionStillValid(void* context) noexcept {
    if (!context || !cycleCurrent()) return false;
    const auto& applied = *static_cast<const balancing::power::BoardOutput*>(context);
    // FAULT保持周期ではOFF適用の一致で成立。ADC異常・物理ESTOPが
    // 残っていても毎回リセットする設計にはしない。
    if (!boardGpio.matchesApplied(applied)) return false;
    return !(applied.prechargeOn || applied.mainOn) || activeCommitAllowed(nullptr);
}
void forceOff(void*) noexcept { boardGpio.forceOff(); }
bool canCommitAllowed(void* context) noexcept {
    return runtimeConfig.canEnabled && completionStillValid(context);
}

// ADCの順序を失った場合は次のDMA完了を正常値と扱えない。
void rejectAdc() noexcept {
    inputError = true;
    observedValid = false;
    boardGpio.forceOff();
}

// IRQから呼ぶ。取得時刻を保存し、poll時刻で再刻印しない。
void capture(unsigned offset) noexcept {
    if (inputError) return;
    // ADC IRQよりDMA完了が先に処理されても、保留OVRを見落とさない。
    if (!adcHandle || __HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR)) {
        rejectAdc();
        return;
    }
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
    if (startupAttempted) return false;
    startupAttempted = true;
    boardGpio.forceOff();
    if (!adc || !timer || !can) return false;
    // main前の固定構築ではリセット原因を渡せない。捕捉済み原因をここで確定する。
    auto appConfig = runtimeConfig.application;
    appConfig.resetCause = watchdog.resetCause(runtimeConfig.batteryResetFlags);
    application.emplace(appConfig);
    // IRQからは観測・停止だけを受け付け、Applicationは起動成功後に実行。
    canHandle = can;
    adcHandle = adc;
    timerHandle = timer;
    lastMs = HAL_GetTick();
    runtimeStarted = balancing::power::startF303Peripherals(runtimeConfig, *adc, *timer, *can,
        reinterpret_cast<std::uint32_t*>(const_cast<std::uint16_t*>(dmaSamples)),
        canPort, watchdog);
    if (!runtimeStarted) {
        const auto saved = __get_PRIMASK();
        __disable_irq();
        canHandle = nullptr;
        adcHandle = nullptr;
        timerHandle = nullptr;
        __set_PRIMASK(saved);
    }
    return runtimeStarted;
}

extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) capture(0);
}
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) capture(3);
}
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* adc) {
    if (adc == adcHandle) rejectAdc();
}
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef* timer) {
    if (timer == timerHandle) {
        if (pendingTicks != std::numeric_limits<std::uint32_t>::max())
            ++pendingTicks;
        // 滞留周期を追いつき実行しない。欠落を検知した時点でOFF要求。
        if (pendingTicks > 1) boardGpio.forceOff();
    }
}

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* can) {
    if (can != canHandle) return;
    // SCEとRX IRQは優先度が異なるため、受信バッチと欠落フラグの更新を排他。
    const auto primask = __get_PRIMASK();
    __disable_irq();
    canPort.capture();
    // 明示停止は次のApplication周期を待たず出力を落とす。イベント自体は保持。
    if (canPort.shutdownPending()) boardGpio.forceOff();
    __set_PRIMASK(primask);
}
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* can) {
    if (can != canHandle) return;
    const auto primask = __get_PRIMASK();
    __disable_irq();
    if (HAL_CAN_GetError(can) & HAL_CAN_ERROR_RX_FOV0) canPort.markRxLost();
    // ABOM復帰前に旧送信を取消すためBOF通知でも直ちに処理する。
    canPort.observeBusOff();
    __set_PRIMASK(primask);
}

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pins) {
    boardGpio.captureFalling(pins);
}

extern "C" void balancing_f303_poll(void) {
    // 起動失敗後やIWDG更新失敗後に制御を再開しない。
    if (!runtimeStarted || !application) return;
    // Cortex-M4単一コアでIRQ更新とスナップショットを排他する。
    const auto primask = __get_PRIMASK();
    __disable_irq();
    const auto ticks = pendingTicks;
    pendingTicks = 0;
    // 周期がない間に停止パルスを消費しない。
    const auto gpio = ticks ? boardGpio.takeInputs() : balancing::power::F303GpioInputs{};
    const std::uint32_t now = HAL_GetTick();
    const std::uint32_t stamp = observedMs;
    // DMA callbackより先にメインが周期を処理するケースも拒否する。
    if (adcHandle && __HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR)) rejectAdc();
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
        const auto tx = canPort.serviceTx();
        application->retryNotifications(tx.emergencyLost, tx.statusLost);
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
    // BRAKE_ACTIVEは観測のみ。主電源導通の代替にはしない。
    // 当該周期の適用成功証跡を送信/IWDGの再確認に共用し、持ち越さない。
    balancing::power::BoardOutput applied{};
    const auto result = balancing::power::runF303CanCycle(*application, canPort, input,
        applyBoard, canCommitAllowed, forceOff, &applied);
    (void)watchdog.refreshAfterCycle(result.cycle, input.nowUs, completionStillValid, &applied);
    if (watchdog.state() == balancing::power::F303WatchdogState::Failed) {
        const auto saved = __get_PRIMASK();
        __disable_irq();
        boardGpio.forceOff();
        canPort.cancelPending();
        runtimeStarted = false;
        __set_PRIMASK(saved);
    }
}
