#pragma once
#include "balancing/app/DriveRuntime.hpp"
#include "balancing/device/I2cPortConfig.hpp"
#include "balancing/control/filter/ImuAttitudeSource.hpp"
#include "balancing/device/F446Watchdog.hpp"

namespace balancing {
/** @brief 独立した静止証明の取得先と校正セッション期限。
 * @note callbackは指定区間全体の静止を証明する。単に現在の静止やDISARMEDを返さない。
 * 主ループ専用・非ブロッキング。contextは起動後全期間有効。
 * @spec{CTRL-EST-001}
 */
struct ImuCalibrationConfig {
    void* context{};
    bool (*stationaryThroughout)(void*,std::uint64_t fromUs,std::uint64_t toUs) noexcept{};
    std::uint64_t sessionTimeoutUs{};
    bool verified{};
};

/** @brief 通常FWのIMU固定設定。HALハンドルは別途起動時に借用する。
 * @spec{BOARD-F446-001}
 */
struct ImuRuntimeConfig {
    I2cPortConfig port{};
    Bno055Config sensor{};
    AttitudeFilterConfig filter{};
    ImuCalibrationConfig calibration{};
};

/** @brief USB Hostの基板依存設定。HCDハンドル自体は生成mainから渡す。
 * @spec{BOARD-F446-001}
 * @spec{PROTO-PS5-001}
 */
struct UsbBoardStartupConfig {
    void* vbusContext{};
    bool (*setVbus)(void*,bool) noexcept{};
    std::uint64_t enumerationTimeoutUs{},recoveryTimeoutUs{};
    std::uint8_t irqPriority{};
    bool verified{};
};

/** @brief 通常F446の起動時固定設定の唯一の入口。
 * @warning 人工SIL設定を転記しない。非ゼロ駆動生成・静止証明・機構安全は別の結線。
 * @spec{BOARD-F446-001}
 */
struct F446RuntimeConfig {
    DriveControlConfig drive{};
    Can2ObservationProfile application{};
    MotorObservationConfig motors{};
    bool selfDefinedCan2{};
    ImuRuntimeConfig imu{};
    UsbHostConfig usbHost{};
    UsbBoardStartupConfig usbBoard{};
    F446WatchdogConfig watchdog{};
};

// CAD、取付、通信先、VBUS、保護期限の根拠が揃うまで空。
inline constexpr F446RuntimeConfig productionRuntimeConfig{};

/** @brief 起動前に機能間の接続設定を照合する。HALや実機安全判定とは独立。
 * @spec{BOARD-F446-001}
 */
inline bool validRuntimeConnections(const F446RuntimeConfig& c) noexcept
{
    if (c.application.communication.allowMockPowerRequests ||
        (c.application.faultCapacity && !c.application.faultSlots) ||
        c.selfDefinedCan2!=Can2ServiceLink::validConfig(c.application.communication))
        return false;
    if (c.motors.stopOutput.enabled &&
        (!c.selfDefinedCan2 || !c.motors.stopOutput.verified ||
         !c.motors.rs06MappingVerified || !MotorService::validRs06Ids(c.motors.rs06.motorIds)))
        return false;
    if (c.motors.periodicReport.verified &&
        (!c.motors.stopOutput.enabled || !c.motors.periodicReport.timeoutUs ||
         c.motors.periodicReport.enablePayload[6]!=1u)) return false;
    // 部分設定のままUSBを始めない。設定済みでも下位HCDの検査は別に行う。
    if (c.usbHost.verified || c.usbBoard.verified) {
        if (!c.usbBoard.verified || !validUsbHostConfig(c.usbHost) ||
            !c.usbBoard.setVbus || !c.usbBoard.enumerationTimeoutUs ||
            !c.usbBoard.recoveryTimeoutUs ||
            !DualSenseHidCodec{c.application.usb.hid}.enabled() ||
            c.application.usb.hid.length!=c.usbHost.reportLength)
            return false;
    }
    if (!c.imu.port.verified && (c.imu.sensor.timingVerified || c.imu.filter.verified)) return false;
    if (c.imu.port.verified &&
        (!c.imu.port.timeoutUs || !c.imu.sensor.maxRequestWaitUs ||
         (c.imu.sensor.timingVerified && !c.imu.sensor.maxEvidenceWindowUs)))
        return false;
    if (c.imu.calibration.verified &&
        (!c.imu.port.verified || !c.imu.sensor.timingVerified || !c.imu.filter.verified ||
         !c.imu.calibration.stationaryThroughout || !c.imu.calibration.sessionTimeoutUs))
        return false;
    // IWDGの更新関数は実際の起動処理が所有する。設定から二重結合しない。
    if (c.application.watchdog.verified || c.application.watchdog.refresh) return false;
    return true;
}
}
