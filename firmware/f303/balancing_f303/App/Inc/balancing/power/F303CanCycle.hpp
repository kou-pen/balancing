#pragma once
#include "balancing/power/F303CanPort.hpp"
#include "balancing/power/application.hpp"

namespace balancing::power {

/** @brief 出力適用後、送信直前に基板側の停止ラッチ・周期・入力を再確認する。
 * @warning IRQ排他中に呼ばれるため非ブロッキングとし、実機では検証済みの基板接続が必要。
 * @spec{BOARD-F303-001}
 */
using CanCommitAllowed = bool (*)(void* context) noexcept;

/** @brief FIFOから明示停止を取得した時点で両出力OFFを要求する。
 * @warning IRQ排他中の短い非ブロッキング処理とする。
 * @spec{BOARD-F303-001}
 */
using CanForceOff = void (*)(void* context) noexcept;

/** @brief 1周期の制御結果とHAL受付件数。物理CAN送信完了とは別。
 * @spec{PROTO-PWR-001}
 */
struct F303CanCycleResult {
    CycleResult cycle{};
    std::size_t submitted{};
    F303TxEvents terminals{}; ///< 受付とは独立した終端回収
    bool suppressed{false}; ///< 適用失敗・送信直前のガードによる抑止（受付件数とは別）
};

/** @brief CAN受信バッチをApplicationに渡し、適用成功後だけ当該周期の候補を送信する。
 * @param application 電源状態の唯一の所有者。
 * @param port 設定済みのCANポート。既定起動では開始しない。
 * @param input IRQと排他して採取した周期入力。rx・停止状態はポート採取値で更新。
 * @param result 論理周期結果・メールボックス受付件数・終端回収の書込み先。
 * @param apply GPIO適用先。失敗時は両出力OFF、IRQラッチとの競合対策は適用先の責務。
 * @param commit 出力適用後の安全再確認。nullptrでは送信しない。
 * @param forceOff FIFO採取で明示停止を発見した時の即時OFF接続先。
 * @param context コールバックの共通コンテキスト。
 * @warning 実機の即時物理遮断・TX期限値確定・終端の実測は未実施。実機起動を許可しない。
 * @spec{BOARD-F303-001}
 * @spec{PROTO-PWR-001}
 */
void runF303CanCycle(Application& application, F303CanPort& port,
                     CycleInput& input, F303CanCycleResult& result,
                     ApplyBoardOutput apply, CanCommitAllowed commit,
                     CanForceOff forceOff, void* context,
                     QueryRequestedStop requested = nullptr) noexcept;
} // namespace balancing::power
