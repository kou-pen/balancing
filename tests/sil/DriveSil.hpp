#pragma once
#include "balancing/app/DriveRuntime.hpp"
#if defined(__arm__) || defined(__thumb__)
#error "The SIL drive adapter must never be built for ARM firmware."
#endif
#include "balancing/app/DriveExecution.hpp"
#include "balancing/app/F446RuntimeConfig.hpp"

namespace balancing {
using DriveSilConfig=DriveExecutionConfig;
using DriveSilResult=DriveExecutionResult;
/** @brief 人工の制御・通信設定。ホスト試験専用で実機バイナリには存在しない。
 * @spec{BOARD-F446-001}
 */
struct DriveSilProfile {
    Can2ObservationProfile communication{};
    StateEstimatorConfig estimator{};
    BalanceControlConfig controller{};
    MotorCommandConfig converter{};
    ArmTimeoutConfig arm{};
    SequenceInterlocks interlocks{};
    DriveSilConfig tx{};
    std::optional<F446RuntimeConfig> physicalProfile{}; // 人工値で通常の結合検査を通すホスト専用入力
    unsigned failCompositionAfterDriveFrames{}; // 0: 無効。ホスト故障注入のみ
};
/** @brief 模擬CAN起動前の一回限りのSIL設定。
 * @spec{BOARD-F446-001}
 */
bool initializeDriveSil(const DriveSilProfile&) noexcept;
/** @brief 最新のSIL周期固有結果。共通ApplicationObservationには含めない。
 * @spec{BOARD-F446-001}
 */
std::optional<DriveSilResult> driveSilObservation() noexcept;
}
