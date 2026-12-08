#pragma once
#include "stm32f3xx_hal.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief HAL初期化前にIWDGを含むRCCリセット原因を保存する。
 * @spec{BOARD-F303-001}
 */
void balancing_f303_capture_reset_flags(void);

/** @brief 起動固定設定に従いADC DMA・TIM2および必要な周辺を開始する。
 * @param adc ADC1の生成済みHALハンドル。
 * @param timer TIM2の生成済みHALハンドル。
 * @param can CAN初期化済みハンドル。停止中に受信フィルタを設定する。
 * @return 必要な開始処理がすべて成功した場合true。同一起動中の再試行不可。
 * @warning 既定設定では電源ON、CAN開始・送信、IWDG開始を行わない。
 * @spec{BOARD-F303-001}
 */
bool balancing_f303_start(ADC_HandleTypeDef* adc, TIM_HandleTypeDef* timer,
                          CAN_HandleTypeDef* can);

/** @brief IRQの観測と周期通知を取得し既存Applicationを評価する。
 * @warning 既定はON禁止。実機書込み用ではない。
 * @spec{BOARD-F303-001}
 */
void balancing_f303_poll(void);

#ifdef __cplusplus
}
#endif
