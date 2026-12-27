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

/** @brief 実機駆動の明示採用設定。期限は実バス測定に基づく。
 * @warning 数値経路の合格だけではverifiedにしない。既定は停止専用。
 * @spec{BOARD-F446-001}
 * @spec{PROTO-RS06-001}
 * @spec{PROTO-C620-001}
 */
struct PhysicalDriveOutputConfig {
    bool enabled{},verified{};
    std::uint64_t rs06TxTimeoutUs{},c620TxTimeoutUs{};
};

/** @brief 通常F446の起動時固定設定の唯一の入口。
 * @warning 人工SIL設定を転記しない。静止証明・機構安全・送信期限の実機確認を要求する。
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
    PhysicalDriveOutputConfig output{};
};

#ifdef BALANCING_F446_USB_BENCH
/** @brief DualSenseとCAN2の接続確認専用。駆動・電源要求・IWDG・IMUは未設定のまま。
 * @warning 値は公開情報に基づく未実測の候補。製品設定へ転記しない。
 * VBUSは基板のTPS2553が常時供給するため、切替え関数は何もしない。
 * @spec{PROTO-PS5-001}
 */
constexpr F446RuntimeConfig usbBenchRuntimeConfig() noexcept
{
    F446RuntimeConfig c{};
    auto& hid = c.application.usb.hid;
    hid.reportId = 0x01;
    hid.length = 64;
    hid.forward = HidAxis{2, 0, 128, 255, true, 1.0f};
    hid.yaw = HidAxis{3, 0, 128, 255, true, 1.0f}; // 左旋回が正。右スティック左(0)を正にする
    hid.options = HidButton{9, 0x20};
    hid.circle = HidButton{8, 0x40};
    hid.verified = true;
    c.application.usb.reportTimeoutUs = 100000;
    c.application.usb.armHoldUs = 1000000;
    c.application.usb.disarmHoldUs = 500000;
    c.usbHost = {0x054C, 0x0CE6, 3, 0x84, 64, 4, 64, 100000, true};
    c.usbBoard = {nullptr, [](void*, bool) noexcept { return true; }, 5000000, 1000000, 5, true};
    // 要求期限100ms、基本配信100ms、配信有効200ms、詳細周期10ms以上・期限10s以内。
    c.selfDefinedCan2 = true;
    c.application.communication = {100000, 100000, 200000, 10, 10000, 4, 0xC000, false};
    // 途絶100ms、中立保持500ms、1m/s・1rad/s、中立幅0.1、変化率1/s。
    c.application.operatorConfig = {100000, 500000, 1.0f, 1.0f, 0.1f, 0.1f, 1.0f, 1.0f, true};
    // 状態表示（DISARMED、ARMING、BALANCING、FAULTの順）。緑点灯、青点滅、青点灯、赤点滅。
    // ブザーは鳴らさない。出力ピンは起動時に結合する。
    c.application.indicator = {{{{false, true, false, 0, 0},
                                 {false, false, true, 0, 250000},
                                 {false, false, true, 0, 0},
                                 {true, false, false, 0, 250000}}}, true};
    // BNO055は生値の読出しだけ（期限5ms、要求待ち100ms）。取付変換・校正・姿勢は未設定。
    c.imu.port = {5000, true};
    c.imu.sensor = {0, 100000, false};
    return c;
}
inline constexpr F446RuntimeConfig productionRuntimeConfig = usbBenchRuntimeConfig();
#else
// CAD、取付、通信先、VBUS、保護期限の根拠が揃うまで空。
inline constexpr F446RuntimeConfig productionRuntimeConfig{};
#endif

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
         !c.imu.calibration.sessionTimeoutUs))
        return false;
    // IWDGの更新関数は実際の起動処理が所有する。設定から二重結合しない。
    if (c.application.watchdog.verified || c.application.watchdog.refresh) return false;
    return true;
}

/** @brief 実機駆動の起動固定条件。観測時のARM条件は別途評価する。
 * @note 不足時は非ゼロを結合しない。受信・停止専用起動を妨げない。
 * @spec{BOARD-F446-001}
 * @spec{BEHAV-001}
 */
inline bool validPhysicalDriveConfiguration(const F446RuntimeConfig& c) noexcept
{
    // 期限の認定は実測が必要。0や周期以下では周期送達の監視が成立しない。
    // 診断と駆動が同じ設定検査を使い、符号/比/ゲインの別実装を作らない。
    if (!validRuntimeConnections(c) || !c.output.enabled || !c.output.verified ||
        c.output.rs06TxTimeoutUs<=4000u || c.output.c620TxTimeoutUs<=2000u ||
        c.drive.domain!=ControlDomain::Physical ||
        !c.motors.stopOutput.enabled || !c.motors.stopOutput.verified ||
        inspectArmMotorConfiguration(c.motors,c.selfDefinedCan2)!=ArmReadinessIssue::None ||
        inspectArmConfiguration(c.drive,true)!=ArmReadinessIssue::None ||
        !c.imu.port.verified || !c.imu.sensor.timingVerified ||
        !c.imu.filter.verified || !c.imu.calibration.verified ||
        !c.watchdog.enabled || !c.watchdog.verified ||
        c.application.communication.tokenOrigin==0xD000u ||
        c.application.communication.tokenOrigin==0xD001u)
        return false;
    return StateEstimator{c.drive.estimator,ControlDomain::Physical}.hasMechanismEnvelope() &&
           RemoteControlService{c.application.operatorConfig}.selectedSource().has_value();
}
}
