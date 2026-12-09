#ifndef BALANCING_F446_USB_BRIDGE_H
#define BALANCING_F446_USB_BRIDGE_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief 通常起動時に固定設定を接続する。無効設定は正常な未起動。
 * @return 未有効化または開始成功ならtrue。有効化設定の開始失敗ならfalse。
 * @spec{BOARD-F446-001}
 * @spec{PROTO-PS5-001}
 */
bool balancing_f446_usb_start(HCD_HandleTypeDef* hcd);
#ifdef __cplusplus
}
#endif
#endif
