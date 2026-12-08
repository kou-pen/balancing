#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303BoardGpio.hpp"

namespace balancing::power {
bool startF303Peripherals(const F303RuntimeConfig& config, ADC_HandleTypeDef& adc,
                          TIM_HandleTypeDef& timer, CAN_HandleTypeDef& can,
                          std::uint32_t* dmaBuffer, F303CanPort& port,
                          F303Watchdog& watchdog) noexcept {
    // 起動途中では絶対に電源を要求しない。数値の実機妥当性は別途検証する。
    F303BoardGpio::forceOff();
    if (!dmaBuffer || adc.Instance != ADC1 || timer.Instance != TIM2 ||
        can.Instance != CAN || __get_PRIMASK() != 0u) return false;
    if (config.canEnabled && (!config.txDeadlineMs || config.txDeadlineMs >= 0x80000000u))
        return false;
    if (config.application.powerPinsVerified &&
        (!config.application.controller.verified || !config.application.monitor.verified ||
         !config.canEnabled || !config.watchdog.enabled || !config.watchdog.verified))
        return false;

    // フィルタは停止中に確定し、ADCはTIM2の最初のTRGOより先に待受けさせる。
    if (!port.configure(can) || HAL_ADCEx_Calibration_Start(&adc, ADC_SINGLE_ENDED) != HAL_OK)
        return false;
    if (HAL_ADC_Start_DMA(&adc, dmaBuffer, 6) != HAL_OK) {
        (void)HAL_ADC_Stop_DMA(&adc);
        return false;
    }

    bool canStarted = false;
    const auto fail = [&] {
        // IWDGは開始後停止不能。失敗後の更新は行わず、物理電源OFFを優先。
        F303BoardGpio::forceOff();
        (void)HAL_TIM_Base_Stop_IT(&timer);
        (void)HAL_ADC_Stop_DMA(&adc);
        if (canStarted) (void)HAL_CAN_DeInit(&can);
        return false;
    };
    if (config.canEnabled) {
        if (!port.start(config.txDeadlineMs)) return fail();
        canStarted = true;
    }
    // IWDG初期化のLSI同期中に1kHz周期を発生させない。
    // 失敗時はOFFのまま周辺を停止し、開始済みIWDGは更新しない。
    if (watchdog.start(config.watchdog) == F303WatchdogState::Failed) return fail();
    // 初期化で残ったUPDATEを消して、最初の制御周期をここから開始する。
    __HAL_TIM_CLEAR_FLAG(&timer, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&timer) != HAL_OK) return fail();
    return true;
}
} // namespace balancing::power
