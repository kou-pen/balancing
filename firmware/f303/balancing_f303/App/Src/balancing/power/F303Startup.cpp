#include "balancing/power/F303Startup.hpp"
#include "balancing/power/F303BoardGpio.hpp"

namespace balancing::power {
bool startF303Peripherals(const F303RuntimeConfig& config, ADC_HandleTypeDef& adc,
                          TIM_HandleTypeDef& timer, CAN_HandleTypeDef& can,
                          std::uint32_t* dmaBuffer, F303CanPort& port,
                          F303Watchdog& watchdog) noexcept {
    // 起動途中では絶対に電源を要求しない。数値の実機妥当性は別途検証する。
    F303BoardGpio::forceOff();
    if (!dmaBuffer || !adc.DMA_Handle || adc.Instance != ADC1 || timer.Instance != TIM2 ||
        can.Instance != CAN || __get_PRIMASK() != 0u) return false;
    if (config.canEnabled && (config.txDeadlineMs<2u || config.txDeadlineMs >= 0x80000000u))
        return false;
    if (config.application.powerPinsVerified &&
        (!PowerController::validConfig(config.application.controller) ||
         !PowerMonitor::validConfig(config.application.monitor) ||
         config.application.monitor.minOnBusV>config.application.controller.maxVoltageDifferenceV+config.application.monitor.maxBatteryV ||
         config.application.monitor.maxBusV<config.application.monitor.minBatteryV-config.application.controller.maxVoltageDifferenceV ||
         !config.canEnabled || !config.watchdog.enabled || !config.watchdog.verified))
        return false;

    // フィルタは停止中に確定し、ADCはTIM2の最初のTRGOより先に待受けさせる。
    if (!port.configure(can) || HAL_ADCEx_Calibration_Start(&adc, ADC_SINGLE_ENDED) != HAL_OK)
        return false;
    if (HAL_ADC_Start_DMA(&adc, dmaBuffer, 6) != HAL_OK ||
        adc.DMA_Handle->State!=HAL_DMA_STATE_BUSY ||
        !(adc.DMA_Handle->Instance->CCR & DMA_CCR_EN)) {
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
bool restartF303Adc(ADC_HandleTypeDef& adc,std::uint32_t* dmaBuffer) noexcept {
    // HAL停止処理はHAL tickを使用する。全IRQを禁止したまま呼ばない。
    if (__get_PRIMASK()!=0u || adc.Instance!=ADC1 || !adc.DMA_Handle || !dmaBuffer)
        return false;
    auto* dma=adc.DMA_Handle;
    HAL_NVIC_DisableIRQ(ADC1_2_IRQn);
    HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    __DSB(); __ISB();
    if (HAL_ADC_Stop_DMA(&adc)!=HAL_OK) return false;
    // DMA転送エラーではHAL側がREADYに戻っていても旧フラグが残り得る。
    // ADC停止を確認後、チャネルを停止し既存設定のまま再初期化する。
    __HAL_DMA_DISABLE(dma);
    __HAL_DMA_CLEAR_FLAG(dma,__HAL_DMA_GET_GI_FLAG_INDEX(dma));
    if (HAL_DMA_Init(dma)!=HAL_OK) return false;
    __HAL_ADC_CLEAR_FLAG(&adc,ADC_FLAG_OVR | ADC_FLAG_EOC | ADC_FLAG_EOS);
    adc.State=HAL_ADC_STATE_READY;
    adc.ErrorCode=HAL_ADC_ERROR_NONE;
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    HAL_NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
    // HAL_ADC_Start_DMAは内部DMA開始結果を返さない版がある。
    // 実際のDMA BUSYとENも照合し、成功しない観測は採用しない。
    if (HAL_ADC_Start_DMA(&adc,dmaBuffer,6)!=HAL_OK ||
        dma->State!=HAL_DMA_STATE_BUSY || !(dma->Instance->CCR & DMA_CCR_EN)) {
        (void)HAL_ADC_Stop_DMA(&adc);
        return false;
    }
    return true;
}
} // namespace balancing::power
