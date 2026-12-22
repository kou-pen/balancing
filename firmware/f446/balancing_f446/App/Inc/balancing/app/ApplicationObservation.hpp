#pragma once
#include "balancing_app_bridge.h"
#include "balancing/app/ControlCycle.hpp"
#include "balancing/app/PowerBoardService.hpp"
#include "balancing/app/Can2ServiceLink.hpp"
#include "balancing/app/RemoteControlService.hpp"
#include "balancing/app/DualSenseService.hpp"
#include "balancing/app/DiagnosticsService.hpp"
#include "balancing/app/StatusIndicator.hpp"
#include "balancing/device/StatusIndicatorPort.hpp"
#include "balancing/device/UsbHostPort.hpp"
#include "balancing/app/CycleHealthMonitor.hpp"
#include "balancing/device/MotorObservation.hpp"

namespace balancing {
/** @brief 停止専用送信の診断。送達と物理停止は別。
 * @spec{BEHAV-001}
 * @spec{BOARD-F446-001}
 */
struct StopOutputSummary {
    bool enabled{};
    std::array<Rs06MotorStatus,4> rs06{};
    std::uint64_t zeroQueued{},zeroAccepted{},zeroSent{},zeroDropped{},zeroFailed{};
    std::optional<std::uint64_t> lastZeroSentUs{};
    FaultFlags outputFaults{FaultFlags::None};
};

/** @brief ARM準備の不足項目。実機用診断であって許可判定を代替しない。
 * @spec{BEHAV-001}
 * @spec{BOARD-F446-001}
 */
enum class ArmReadinessIssue : std::uint32_t {
    None=0, ArmDeadline=1u<<0,
    LeftLegCalibration=1u<<1, RightLegCalibration=1u<<2,
    LeftLegGeometry=1u<<3, RightLegGeometry=1u<<4,
    LeftWheelCalibration=1u<<5, RightWheelCalibration=1u<<6,
    Lqr=1u<<7, LegPd=1u<<8, YawPi=1u<<9, WheelTorqueLimits=1u<<10,
    LeftLegAConversion=1u<<11, LeftLegBConversion=1u<<12,
    RightLegAConversion=1u<<13, RightLegBConversion=1u<<14,
    LeftWheelConversion=1u<<15, RightWheelConversion=1u<<16,
    Rs06Mapping=1u<<17, LeftWheelContinuity=1u<<18, RightWheelContinuity=1u<<19,
    Can2NotConfigured=1u<<20, DrivePathUnavailable=1u<<21,
    NoCycleObservation=1u<<22, ImuUnavailable=1u<<23,
    MotorsUnavailable=1u<<24, PowerUnavailable=1u<<25,
    EstimateUnavailable=1u<<26, MechanismUnverified=1u<<27,
    FaultActive=1u<<28, NotDisarmed=1u<<29, GasCylinder=1u<<30,
    AttitudeLimit=1u<<31
};

/** @brief 不足条件を結合。ワイヤの故障ビットではない。
 * @spec{BEHAV-001}
 */
constexpr ArmReadinessIssue operator|(ArmReadinessIssue a,ArmReadinessIssue b) noexcept
{
    return static_cast<ArmReadinessIssue>(static_cast<std::uint32_t>(a)|static_cast<std::uint32_t>(b));
}

/** @brief 固定設定と当該周期の観測を区別する。数学形式PASSは実機安全の証明ではない。
 * @spec{BEHAV-001}
 */
struct ArmReadinessSummary {
    ArmReadinessIssue configuration{ArmReadinessIssue::DrivePathUnavailable};
    ArmReadinessIssue observation{ArmReadinessIssue::NoCycleObservation};
};

/** @brief 非駆動Applicationの一周期分の観測・推定結果。古い結果を再公開しない。
 * @spec{BOARD-F446-001}
 * @spec{CTRL-EST-001}
 */
struct ApplicationObservation {
    BF446AppTimingSnapshot timing{};
    std::optional<MotorObservationSnapshot> motors{};
    ImuAttitude imu{};
    PowerBoardSnapshot power{};
    std::optional<OperatorTarget> operatorTarget{};
    std::optional<ControlTickResult> cycle{};
    std::optional<FaultRecord> fault{};
    DiagnosticSummary diagnostics{};
    Can2ServiceSummary can2{};
    std::optional<IndicatorState> indicator{};
    IndicatorOutputSummary indicatorOutput{};
    UsbHostSummary usbHost{};
    CycleHealthSnapshot cycleHealth{};
    WatchdogSummary watchdog{};
    StopOutputSummary stopOutput{};
    ArmReadinessSummary armReadiness{};
};

/** @brief 主ループで最後の周期診断を取得。初期化前は空。
 * @warning 観測コピーを実機送信の指令として再利用しない。
 * @spec{BOARD-F446-001}
 */
std::optional<ApplicationObservation> applicationObservation() noexcept;

/** @brief 非駆動のCAN2結合試験設定。診断領域はApplicationより長寿命。
 * @spec{BOARD-F446-001}
 */
struct Can2ObservationProfile {
    Can2ServiceConfig communication{};
    OperatorInputConfig operatorConfig{};
    DiagnosticSlot* faultSlots{};
    std::size_t faultCapacity{};
    DualSenseConfig usb{};
    IndicatorConfig indicator{};
    IndicatorOutputConfig indicatorOutput{};
    WatchdogConfig watchdog{};
    bool allowWheelReferenceReset{}; // 起動時の明示許可。操作入力とは未接続
};
/** @brief 起動前にだけ非駆動試験設定を注入する。実機電源要求は常に無効。
 * @spec{BOARD-F446-001}
 */
bool initializeCan2Observation(const Can2ObservationProfile&) noexcept;
/** @brief 周期開始前だけ更新ポートを一回結合。既存設定の上書き禁止。
 * @spec{BOARD-F446-001}
 */
bool bindApplicationWatchdog(WatchdogConfig) noexcept;
/** @brief 明示の車輪相対位置原点変更。既定無効、DISARMED・周期外限定。
 * @note 成功後は次の左右報告を待つ。操作ボタン・CAN要求には未接続。
 * @spec{CTRL-EST-001}
 * @spec{BEHAV-001}
 */
bool resetApplicationWheelReference() noexcept;
/** @brief 主ループ専用。無効設定・未初期化では空。
 * @spec{BOARD-F446-001}
 */
Can2ServiceLink* applicationCan2Link() noexcept;
/** @brief 主ループのUSB完了通知境界。未設定なら空。実USB列挙は別工程。
 * @spec{PROTO-PS5-001}
 */
DualSenseService* applicationDualSense() noexcept;
/** @brief 検証済みUSB設定と非ブロッキング下位Hostを明示接続。既定起動は無効。
 * @spec{PROTO-PS5-001}
 */
bool startApplicationUsbHost(UsbHostConfig,UsbHostBackend) noexcept;
/** @brief USB側の明示操作元選択。状態判断はApplicationの現在状態を用いる。
 * @spec{PROTO-PS5-001}
 */
bool selectApplicationUsbSource(OperatorSource target,std::uint64_t nowUs) noexcept;
/** @brief CANランタイムの背景送信を一度進める。既定起動では何もしない。
 * @spec{BOARD-F446-001}
 */
void serviceCan2ApplicationTx() noexcept;
}
