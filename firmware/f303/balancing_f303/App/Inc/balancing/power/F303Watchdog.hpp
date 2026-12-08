#pragma once
#include "stm32f3xx_hal.h"
#include "balancing/power/application.hpp"
#include <optional>

namespace balancing::power {
/** @brief 起動時固定のIWDG設定。既定では開始しない。
 * @spec{BOARD-F303-001}
 */
struct F303WatchdogConfig {
    bool enabled{};
    bool verified{};
    std::uint16_t divider{}; ///< LSI分周比（4,8,16,32,64,128,256）
    std::uint16_t reload{}; ///< 12bitカウンタ設定。実機値は未確定
};

/** @brief IWDGの起動判断。
 * @spec{BOARD-F303-001}
 */
enum class F303WatchdogState { Undecided, Disabled, Started, Failed };

/** @brief 更新直前の周期・物理入力・停止ラッチ確認。IRQ排他下で呼ぶ。
 * @warning 正常なFAULT保持周期を許容する。CAN送信成功を条件にしない。
 * @spec{BOARD-F303-001}
 */
using WatchdogCommitAllowed = bool (*)(void*) noexcept;

/** @brief IWDG起動と正常周期完了後の更新を一元化。GPIO操作なし。
 * @warning 実機起動はタイマ・安全遮断・LSI実測・リセット中出力確認後のみ。
 * @spec{BOARD-F303-001}
 */
class F303Watchdog {
public:
    /** @brief HAL初期化前のRCC CSRを一度保存し、sticky reset flagsを消費する。
     * @spec{BOARD-F303-001}
     */
    void captureResetFlags() noexcept;

    /** @brief 周辺起動完了後の一回限りの開始判断。IRQ有効状態で呼ぶ。
     * @param config 承認済みの固定設定。未検証・HW自動開始は拒否する。
     * @return Disabledは正常な未開始、Failedは再試行禁止。
     * @spec{BOARD-F303-001}
     */
    F303WatchdogState start(const F303WatchdogConfig& config) noexcept;

    /** @brief 当該周期を一度だけ消費し、完了証跡と再確認成立時だけ更新。
     * @param cycle Applicationの今回の結果。
     * @param nowUs 当該周期の単調時刻 [us]。
     * @param allowed IRQ排他中の短い再確認。nullptrでは更新しない。
     * @param context 再確認先。
     * @return HAL更新成功の場合true。重複・逆行・不完了はfalse。
     * @spec{BOARD-F303-001}
     */
    bool refreshAfterCycle(const CycleResult& cycle, std::uint64_t nowUs,
                           WatchdogCommitAllowed allowed, void* context) noexcept;

    /** @brief 保存済みRCC CSR。sticky flagsの生値。
     * @spec{BOARD-F303-001}
     */
    std::uint32_t resetFlags() const noexcept { return resetFlags_; }

    /** @brief 保存した原因を、実機で確認した電池接続時のフラグと照合する。
     * @param batteryFlags 実測したPOR/PINの組合せ。未確認なら空。
     * @return 未捕捉、異常フラグ併発、設定未確認ではAbnormalOrUnknown。
     * @spec{BOARD-F303-001}
     */
    ResetCause resetCause(std::optional<std::uint32_t> batteryFlags) const noexcept;

    /** @brief 現在の起動/故障状態。
     * @spec{BOARD-F303-001}
     */
    F303WatchdogState state() const noexcept { return state_; }
private:
    IWDG_HandleTypeDef handle_{};
    F303WatchdogState state_{F303WatchdogState::Undecided};
    std::uint32_t resetFlags_{};
    bool captured_{};
    bool seenCycle_{};
    std::uint64_t lastCycleUs_{};
};
} // namespace balancing::power
