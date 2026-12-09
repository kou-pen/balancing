#pragma once
#include "balancing/control/estimator/StateEstimator.hpp"
namespace balancing {
/** @brief 主ループで最後の姿勢を指定周期時刻で評価。未起動は無効。
 * @spec{CTRL-EST-001}
 */
ImuAttitude imuAttitude(std::uint64_t nowUs) noexcept;
/** @brief 初回校正・再校正の明示要求。非駆動かつ独立静止証明が必要。
 * @pre 主ループ専用。受理後も静止証明が途切れれば中断する。
 * @return 校正開始を受理した場合true。完了・ARM許可ではない。
 * @spec{CTRL-EST-001}
 */
bool requestImuCalibration() noexcept;
/** @brief 進行中の校正を中断する。中断後の姿勢は無効、再開は明示要求のみ。
 * @spec{CTRL-EST-001}
 */
void cancelImuCalibration() noexcept;
}
