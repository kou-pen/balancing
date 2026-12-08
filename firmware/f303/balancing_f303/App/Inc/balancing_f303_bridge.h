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

/** @brief 未通電検証用のADC DMA・TIM2周期を開始する。
 * @param adc ADC1の生成済みHALハンドル。
 * @param timer TIM2の生成済みHALハンドル。
 * @param can CAN初期化済みハンドル。停止中に受信フィルタだけ設定する。
 * @return ADC校正・DMA・タイマ開始・CANフィルタ設定がすべて成功した場合true。
 * @warning 電源GPIOの適用、CAN開始・送信、IWDG開始は行わない。
 * @spec{BOARD-F303-001}
 */
bool balancing_f303_start(ADC_HandleTypeDef* adc, TIM_HandleTypeDef* timer,
                          CAN_HandleTypeDef* can);

/** @brief IRQの観測と周期通知を取得し既存Applicationを評価する。
 * @warning 未検証設定では出力適用を接続しない。実機書込み用ではない。
 * @spec{BOARD-F303-001}
 */
void balancing_f303_poll(void);

#ifdef __cplusplus
}
#endif
