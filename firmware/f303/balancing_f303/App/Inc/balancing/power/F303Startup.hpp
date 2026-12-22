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

/** @brief ロジック単体試験専用設定。CANのみ明示有効化し、電源・IWDGは無効のまま。
 * @note 期限は呼出側が明示。未検証の校正値・電源保護値を使用しない。
 * @spec{BOARD-F303-001}
 */
constexpr F303RuntimeConfig logicBenchConfig(std::uint32_t txDeadlineMs) noexcept {
    F303RuntimeConfig config{};
    config.canEnabled=true;
    config.txDeadlineMs=txDeadlineMs;
    return config;
}

/** @brief 単体電源試験の固定構成。通常の全保護を維持し、自動投入だけを禁止する。
 * @warning 既定では能動出力不可。認定済み配線・校正・閾値・CAN・IWDGを別途設定する。
 * @spec{BOARD-F303-001}
 */
constexpr F303RuntimeConfig powerBenchConfig(F303RuntimeConfig approved={}) noexcept {
    approved.application.controller.manualStartOnly=true;
    return approved;
}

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
/** @brief Cブリッジとホスト試験が共用する一回限りの起動入口。
 * @pre GPIO/HAL初期化済み、リセット原因捕捉済み、IRQ有効。
 * @warning 実機の設定値はCブリッジ側で確定する。起動後の変更不可。
 * @spec{BOARD-F303-001}
 */
bool startF303Runtime(const F303RuntimeConfig& config, ADC_HandleTypeDef* adc,
                      TIM_HandleTypeDef* timer,CAN_HandleTypeDef* can) noexcept;

/** @brief ADC/DMA停止・エラー状態解消・新規6半語転送の開始。
 * @pre 両電源OFF、メイン文脈、SysTick等のIRQ有効。ADC1/DMA1 ch1専用。
 * @warning ADC/DMA IRQは成功・失敗とも無効のまま返す。
 * 呼出側は観測キャッシュを失効し、成功時のみIRQを再許可する。
 * @spec{BOARD-F303-001}
 */
bool restartF303Adc(ADC_HandleTypeDef& adc,std::uint32_t* dmaBuffer) noexcept;
} // namespace balancing::power
