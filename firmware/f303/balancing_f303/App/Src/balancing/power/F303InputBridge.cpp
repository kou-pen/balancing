#include "balancing_f303_bridge.h"
#include "balancing/power/F303CanCycle.hpp"
#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303PowerBenchConfig.hpp"
#include "balancing/power/F303PowerTrace.hpp"
#include "main.h"
#include "balancing/power/F303BoardGpio.hpp"
#include "balancing/power/F303Clock.hpp"
#include "balancing/power/F303IrqGuard.hpp"
#include <cstdint>
#include <limits>

// 投入診断。SWDでシンボル名から読み出すため外部リンケージにする。
balancing::power::F303PowerTrace balancing_f303_trace{};

namespace {
using balancing::power::Application;
using balancing::power::CycleInput;

// 実機設定はここに集約する。推定値・人工試験値を設定しない。
constexpr balancing::power::F303RuntimeConfig productionConfig{};
#if defined(BALANCING_F303_LOGIC_BENCH) && defined(BALANCING_F303_POWER_BENCH)
#error "logic and power bench modes are exclusive"
#endif
#ifdef BALANCING_F303_POWER_BENCH
// 承認済みの暫定値は専用ヘッダに置く。製品設定へ転記しない。
constexpr auto powerBench=balancing::power::approvedPowerBenchConfig();
static_assert(powerBench.application.controller.manualStartOnly);
#endif
#ifdef BALANCING_F303_LOGIC_BENCH
// 試験用ELFのみ。期限はビルド時の明示値で、製品設定へ転記しない。
#ifndef BALANCING_F303_LOGIC_TX_DEADLINE_MS
#error "logic bench requires an explicit CAN TX deadline"
#endif
static_assert(BALANCING_F303_LOGIC_TX_DEADLINE_MS >= 2 &&
              BALANCING_F303_LOGIC_TX_DEADLINE_MS < 0x80000000u,
              "invalid logic bench TX deadline");
constexpr auto logicConfig=balancing::power::logicBenchConfig(BALANCING_F303_LOGIC_TX_DEADLINE_MS);
static_assert(!logicConfig.application.powerPinsVerified && !logicConfig.watchdog.enabled,
              "logic bench must never enable power or watchdog");
#endif
bool canEnabled{};
std::optional<Application> application;
balancing::power::F303BoardGpio boardGpio{};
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
volatile std::uint64_t observedUs{};
volatile bool observedValid{};
volatile bool inputError{};
std::uint64_t nextAdcRetryUs{}; // 再試行間隔はソフトウェア負荷制限
volatile std::uint32_t pendingTicks{};
balancing::power::F303Clock clock{};

// いずれも短いIRQ排他内から呼ぶ。新規周期に古い結果を適用しない。
// 次周期通知1件は追いつき可能。2件以上の滞留は従来通り遮断。
bool tickWindowValid() noexcept {
    const auto queued = pendingTicks +
        ((timerHandle && __HAL_TIM_GET_FLAG(timerHandle, TIM_FLAG_UPDATE)) ? 1u : 0u);
    return runtimeStarted && timerHandle && pendingTicks <= 1u && queued <= 1u;
}
bool activeCommitAllowed(void*) noexcept {
    // 通常CANフレームを未読というだけでFAULTにしない。停止は採取して判定する。
    canPort.capture();
    // completionStillValidからも呼ばれる。FIFOを自分で空にした停止は
    // RX IRQを待たず遮断し、次周期の状態遷移用ラッチを保持する。
    if (canPort.shutdownPending()) boardGpio.forceOff();
    return tickWindowValid() &&
           !inputError && adcHandle &&
           !__HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR) && canHandle &&
           canHandle->State == HAL_CAN_STATE_LISTENING &&
           watchdog.state() == balancing::power::F303WatchdogState::Started &&
           !canPort.blocksCommit();
}
// 適用拒否の理由がCAN OFF/非常停止だけかを確認する。他の異常があれば両方false。
balancing::power::RequestedStop requestedStop(void*) noexcept {
    balancing::power::BasepriGuard guard;
    canPort.capture();
    bool estop = false;
    const bool healthy = boardGpio.healthyExceptEstop(estop) &&
        canPort.onlyOffOrNothingPending() && tickWindowValid() && !inputError && adcHandle &&
        !__HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR) &&
        watchdog.state() == balancing::power::F303WatchdogState::Started;
    if (!healthy) return {};
    return {canPort.offPending(), estop};
}
bool applyBoard(void* context, const balancing::power::BoardOutput& output) noexcept {
    if (!context || !boardGpio.apply(output, activeCommitAllowed, nullptr)) return false;
    *static_cast<balancing::power::BoardOutput*>(context) = output;
    return true;
}
bool completionStillValid(void* context) noexcept {
    if (!context || !tickWindowValid()) return false;
    const auto& applied = *static_cast<const balancing::power::BoardOutput*>(context);
    // FAULT保持周期ではOFF適用の一致で成立。ADC異常・物理ESTOPが
    // 残っていても毎回リセットする設計にはしない。
    if (!boardGpio.matchesApplied(applied)) return false;
    return !(applied.prechargeOn || applied.mainOn) || activeCommitAllowed(nullptr);
}
void forceOff(void*) noexcept { boardGpio.forceOff(); }
bool canCommitAllowed(void* context) noexcept {
    return canEnabled && completionStillValid(context);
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
    observedUs = clock.sample();
    observedValid = true;
}
}

extern "C" void balancing_f303_capture_reset_flags(void) {
    watchdog.captureResetFlags();
}

extern "C" bool balancing_f303_start(ADC_HandleTypeDef* adc, TIM_HandleTypeDef* timer,
                                     CAN_HandleTypeDef* can) {
#ifdef BALANCING_F303_LOGIC_BENCH
    return balancing::power::startF303Runtime(logicConfig,adc,timer,can);
#elif defined(BALANCING_F303_POWER_BENCH)
    return balancing::power::startF303Runtime(powerBench,adc,timer,can);
#else
    return balancing::power::startF303Runtime(productionConfig,adc,timer,can);
#endif
}

bool balancing::power::startF303Runtime(const F303RuntimeConfig& config,ADC_HandleTypeDef* adc,
                                       TIM_HandleTypeDef* timer,CAN_HandleTypeDef* can) noexcept {
    if (startupAttempted) return false;
    startupAttempted = true;
    boardGpio.forceOff();
    if (!adc || !timer || !can || !clock.start()) return false;
    // main前の固定構築ではリセット原因を渡せない。捕捉済み原因をここで確定する。
    auto appConfig = config.application;
    appConfig.resetCause = watchdog.resetCause(config.batteryResetFlags);
    {
        balancing::power::BasepriGuard guard;
        boardGpio.configureOutputs(config.application.powerPinsVerified);
    }
    canEnabled=config.canEnabled;
    application.emplace(appConfig);
    // IRQからは観測・停止だけを受け付け、Applicationは起動成功後に実行。
    canHandle = can;
    adcHandle = adc;
    timerHandle = timer;
    runtimeStarted = balancing::power::startF303Peripherals(config, *adc, *timer, *can,
        reinterpret_cast<std::uint32_t*>(const_cast<std::uint16_t*>(dmaSamples)),
        canPort, watchdog);
    if (!runtimeStarted) {
        balancing::power::BasepriGuard guard;
        canHandle = nullptr;
        adcHandle = nullptr;
        timerHandle = nullptr;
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
    // BASEPRIを使用し、Priority 0 EXTIは遮断しない。
    balancing::power::BasepriGuard guard;
    canPort.capture();
    // 明示停止は次のApplication周期を待たず出力を落とす。イベント自体は保持。
    if (canPort.shutdownPending()) boardGpio.forceOff();
}
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* can) {
    if (can != canHandle) return;
    balancing::power::BasepriGuard guard;
    // RX_FOV0のsticky消費とBOFによる即時取消を排他内で処理する。
    canPort.onError();
    if (canPort.shutdownPending()) boardGpio.forceOff();
}

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pins) {
    boardGpio.captureFalling(pins);
}

extern "C" void balancing_f303_poll(void) {
    // 起動失敗後は制御を再開しない。
    if (!runtimeStarted || !application) return;
    // 周期通知がない間はDWT時計を読まず、ADC異常・TX監視がない限りIRQ遮断も省く。
    if (pendingTicks == 0u) {
        const bool ovr = adcHandle && __HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR);
        if (!inputError && !ovr && !canPort.hasActiveTx()) return;
        balancing::power::BasepriGuard guard;
        if (ovr) rejectAdc();
        if (inputError) canPort.cancelForShutdown();
        const auto tx = canPort.serviceTx();
        if (canPort.shutdownPending()) boardGpio.forceOff();
        application->retryNotifications(tx.emergencyLost, tx.statusLost);
        return;
    }
    CycleInput input{};
    bool adcFailed = false;
    std::uint16_t unsafePins = 0;
    {
        // Cortex-M4単一コアでPriority 1以上のIRQ更新とスナップショットを排他する。
        balancing::power::BasepriGuard guard;
        const auto ticks = pendingTicks;
        pendingTicks = 0;
        const auto gpio = ticks ? boardGpio.takeInputs() : balancing::power::F303GpioInputs{};
        // ADC観測と同じDWT時計。64bit時刻もIRQ排他内でコピーする。
        const auto now = clock.sample();
        const auto stamp = observedUs;
        // DMA callbackより先にメインが周期を処理するケースも拒否する。
        if (adcHandle && __HAL_ADC_GET_FLAG(adcHandle, ADC_FLAG_OVR)) rejectAdc();
        adcFailed = inputError;
        const bool valid = observedValid && !adcFailed;
        const std::uint16_t imon = observed[0], vbat = observed[1], drive = observed[2];
        input.pendingTicks = ticks;
        input.nowUs = now;
        input.adc = {valid && stamp <= now, vbat, drive, imon, stamp};
        unsafePins = gpio.unsafePins;
        input.estopOk = gpio.estopOk;
        // OFF中もADC異常をFAULTへ遷移させ、自動起動意図を破棄する。
        input.hardwareFault = gpio.hardwareFault || adcFailed;
        input.shutdownPending = !gpio.estopOk || gpio.hardwareFault || adcFailed;
    }
    // BRAKE_ACTIVEは観測のみ。主電源導通の代替にはしない。
    // 当該周期の適用成功証跡を送信/IWDGの再確認に共用し、持ち越さない。
    balancing::power::BoardOutput applied{};
    balancing::power::F303CanCycleResult result{};
    balancing::power::runF303CanCycle(*application, canPort, input, result,
        applyBoard, canCommitAllowed, forceOff, &applied,
        requestedStop);
    (void)watchdog.refreshAfterCycle(result.cycle, input.nowUs, completionStillValid, &applied);
    {
        // 記録だけを行う。出力・状態の判定には使わない。
        using namespace balancing::power;
        const auto& power = result.cycle.power;
        const unsigned flags = (power.prechargeRequested ? TracePrecharge : 0) |
            (power.mainRequested ? TraceMain : 0) |
            (power.state == PowerState::Fault ? TraceFault : 0) |
            (result.cycle.completed ? TraceCompleted : 0) |
            (input.estopOk ? TraceEstopOk : 0) | (input.hardwareFault ? TraceHardwareFault : 0) |
            (input.shutdownPending ? TraceShutdownPending : 0) |
            (input.pendingTicks > 1 ? TraceLateTick : 0);
        const unsigned unsafe = ((unsafePins & TPS_FLT_T_N_Pin) ? TraceTpsT : 0) |
            ((unsafePins & TPS_FLT_I_N_Pin) ? TraceTpsI : 0) |
            ((unsafePins & ESTOP_OK_Pin) ? TraceEstop : 0);
        balancing_f303_trace.push({input.adc.batteryCount, input.adc.driveBusCount,
            input.adc.currentCount, static_cast<std::uint8_t>(flags),
            static_cast<std::uint8_t>(unsafe)});
    }
    // 異常を状態機械へ伝え、物理OFF適用を確認してからのみ計測を再開。
    // 復旧してもFAULTは保持。新しい有効観測と明示ONが別途必要。
    bool recoverAdc = false;
    {
        balancing::power::BasepriGuard guard;
        recoverAdc = adcFailed && input.nowUs >= nextAdcRetryUs && adcHandle &&
            result.cycle.completed && !applied.prechargeOn && !applied.mainOn &&
            boardGpio.matchesApplied(applied) &&
            watchdog.state() != balancing::power::F303WatchdogState::Failed;
    }
    if (recoverAdc) {
        nextAdcRetryUs = input.nowUs + 100000u;
        const bool restarted = balancing::power::restartF303Adc(*adcHandle,
            reinterpret_cast<std::uint32_t*>(const_cast<std::uint16_t*>(dmaSamples)));
        balancing::power::BasepriGuard guard;
        observedValid = false;
        inputError = !restarted;
        if (restarted) {
            HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
            HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
        }
    }
}
