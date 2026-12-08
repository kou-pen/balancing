#pragma once
#include "balancing/power/F303CanPort.hpp"
#include "balancing/power/F303Watchdog.hpp"

namespace balancing::power {

/** @brief 基板起動時の固定設定。空の設定は実機投入・CAN開始・IWDG開始を禁止する。
 * @spec{BOARD-F303-001}
 */
struct F303RuntimeConfig {
    ApplicationConfig application{};
    bool canEnabled{};
    std::uint32_t txDeadlineMs{}; ///< CAN受付から終端観測までの期限 [ms]
    F303WatchdogConfig watchdog{};
    std::optional<std::uint32_t> batteryResetFlags{}; ///< 実機で確認した電池接続時のPOR/PIN組合せ
};

/** @brief 起動済みHALハンドルからADC DMA、CAN、IWDG、TIM2を順序付きで開始。
 * @param config 起動固定設定。能動電源には検証済み電源設定・CAN・IWDGが必要。
 * @param adc ADC1ハンドル。
 * @param timer TIM2ハンドル。
 * @param can CANハンドル。
 * @param dmaBuffer 3チャネル×2組の半語バッファを指すHAL API用アドレス。
 * @param port 停止中のCANポート。
 * @param watchdog リセット原因を保存済みのIWDGオブジェクト。
 * @return 全ての必要な開始処理が成功した場合true。
 * @pre GPIO初期化済み、IRQ有効、同一起動中に一度だけ呼ぶ。
 * @warning 失敗時は電源OFF要求・開始済み周辺の停止を試みる。IWDG開始済みなら停止不能。
 * @spec{BOARD-F303-001}
 */
bool startF303Peripherals(const F303RuntimeConfig& config, ADC_HandleTypeDef& adc,
                          TIM_HandleTypeDef& timer, CAN_HandleTypeDef& can,
                          std::uint32_t* dmaBuffer, F303CanPort& port,
                          F303Watchdog& watchdog) noexcept;
} // namespace balancing::power
