#ifndef BALANCING_F446_IMU_BRIDGE_H
#define BALANCING_F446_IMU_BRIDGE_H
#include "stm32f4xx_hal.h"
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
/** @brief I2C1観測入口。無効設定は正常な未起動、明示設定の開始失敗はfalse。
 * @spec{BOARD-F446-001}
 */
bool balancing_f446_imu_start(I2C_HandleTypeDef* handle);
/** @brief メインループでのみ非同期I2Cを進める。
 * @spec{BOARD-F446-001}
 */
void balancing_f446_imu_poll(void);
/** @brief C ABI経由でIMUの静止バイアス校正を要求する。
 * @spec{CTRL-EST-001}
 */
bool balancing_f446_request_imu_calibration(void);
/** @brief C ABI経由で進行中のIMU校正を中断する。
 * @spec{CTRL-EST-001}
 */
void balancing_f446_cancel_imu_calibration(void);
#ifdef __cplusplus
}
#include "balancing/app/F446RuntimeConfig.hpp"
#include "balancing/device/I2cPort.hpp"
namespace balancing {
/** @brief 起動時の固定設定でI2C観測を構築。静止証明は本番未接続。
 * @spec{BOARD-F446-001}
 */
bool startImuObservation(I2C_HandleTypeDef* handle,const ImuRuntimeConfig& config) noexcept;
}
#endif
#endif
