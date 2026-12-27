#pragma once
#include "balancing/power/F303Startup.hpp"

namespace balancing::power {

/** @brief 電源単体試験(PowerBench)専用の暫定設定。2026-12-27に利用者が承認した値。
 * @warning 製品設定ではない。ADC換算は暫定(電圧は実機2点、電流はデータシート式で未校正)。
 * 突入電流・遮断性能は未測定。主保護はTPS48111とヒューズ。DC-DCのみの構成を想定し、
 * 負荷を追加する前に閾値を再評価する。自動投入せず、明示ONだけを受け付ける。
 * @spec{BOARD-F303-001}
 */
constexpr F303RuntimeConfig approvedPowerBenchConfig() noexcept {
    F303RuntimeConfig config{};

    auto& controller = config.application.controller;
    controller.verified = true;
    // 5.0 Vでは約4.7 Vの差でメインを閉じ、TPSの電流異常で遮断した(12/27実測)。
    // J5を22 Ωへ交換する前提で2.0 Vに戻す。
    controller.maxVoltageDifferenceV = 2.0F;
    controller.stableUs = 50000;
    controller.prechargeTimeoutUs = 2000000;
    controller.overlapSettleUs = 20000;
    controller.overlapTimeoutUs = 200000;
    controller.busCheckTimeoutUs = 200000;
    controller.maxOnVoltageDifferenceV = 3.0F;
    controller.observationMaxAgeUs = 5000;

    auto& monitor = config.application.monitor;
    monitor.verified = true;
    monitor.battery = {0, 4095, 0.01535F, 0.0F};
    monitor.driveBus = {0, 4095, 0.01543F, 0.0F};
    // TPS4811-Q1: VIMON = (VSNS+VOS) x 0.9 x RIMON/RSET。0.2 mΩ, 10 kΩ, 100 Ω, VDDA 3.3 V。
    // VOS(±200 µV)は±1 A相当で、個体校正していない。
    monitor.current = {0, 4095, 0.0448F, 0.0F};
    monitor.minBatteryV = 37.0F;
    monitor.maxBatteryV = 52.0F;
    monitor.minOnBusV = 34.0F;
    monitor.maxBusV = 52.0F;
    monitor.maxAbsCurrentA = 5.0F;
    // 1 µs: 超過した新規サンプルが2回続けば遮断(1 kHz取得で約1 ms)。
    monitor.overcurrentHoldUs = 1;
    monitor.observationMaxAgeUs = 5000;
    monitor.busZeroToleranceV = 0.5F;

    config.application.powerPinsVerified = true;
    config.canEnabled = true;
    config.txDeadlineMs = 10;
    // LSI公称40 kHz(30〜50 kHz): (999+1)x4/40 kHz = 100 ms(80〜133 ms)。
    config.watchdog = {true, true, 4, 999};
    // 実基板の電源投入で読んだPOR+PIN+V18PWR。一致した起動はOFF、それ以外はFAULT。
    // 単体試験は自動投入しないため、OFFでも明示ONまで出力しない。
    config.batteryResetFlags = std::optional<std::uint32_t>{0x0C800000U};
    return powerBenchConfig(config);
}

} // namespace balancing::power
