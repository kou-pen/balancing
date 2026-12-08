#pragma once
#include "stm32f3xx_hal.h"
#include "balancing/power/PowerCan.hpp"

namespace balancing::power {

/** @brief 一周期の受信バッチと、満杯でも保持する既知停止イベント。
 * @spec{PROTO-PWR-001}
 */
struct F303CanSnapshot {
    PowerCanRx rx{};
    PowerCommand shutdown{PowerCommand::None};
};

/** @brief F303のbxCANと共通電源Codecの境界。GPIO操作は所有しない。
 * @warning configureは停止中のみ。capture/take/markRxLost/blocksCommit/cancelPending/submitは呼出側がIRQ排他する。
 *          実機接続には即時遮断ラッチ、送信期限、エラー復旧の統合が別途必要。
 * @spec{BOARD-F303-001}
 * @spec{PROTO-PWR-001}
 */
class F303CanPort {
public:
    /** @brief HAL初期化済みの単一CANに6個の完全一致フィルタを設定。
     * @param can CAN初期化済み・停止中のハンドル。
     * @return 全14バンクの設定成功。失敗時は受信・送信を許可しない。
     * @spec{PROTO-PWR-001}
     */
    bool configure(CAN_HandleTypeDef& can) noexcept;

    /** @brief 設定済みCANを開始し、FIFO0受信・欠落・エラー通知を有効化する。
     * @return 全処理が成功した場合true。開始失敗時はDeInitし、再初期化まで使用不可。
     * @warning 実機での呼出は安全遮断・GPIO接続確認後のみ。既定起動では呼ばない。
     * @spec{BOARD-F303-001}
     * @spec{PROTO-PWR-001}
     */
    bool start() noexcept;

    /** @brief FIFO0の最大3フレームを採取。停止はバッチ容量に依存せず記録。
     * @warning IRQから呼ぶ場合も上位制御やGPIO操作を行わない。
     * @spec{PROTO-PWR-001}
     */
    void capture() noexcept;

    /** @brief FIFO欠落・バスエラーの通知を次のスナップショットに反映。
     * @spec{PROTO-PWR-001}
     */
    void markRxLost() noexcept { pending_.rx.lost = true; }

    /** @brief 一度だけ消費する周期入力。新規受信と排他して呼ぶ。
     * @spec{PROTO-PWR-001}
     */
    F303CanSnapshot take() noexcept;

    /** @brief 未処理停止イベントまたはFIFO残留の有無。IRQ排他下で使用する。
     * @spec{PROTO-PWR-001}
     */
    bool blocksCommit() const noexcept;

    /** @brief 既存メールボックスへの取消要求。取消完了とは区別する。
     * @spec{PROTO-PWR-001}
     */
    void cancelPending() noexcept;


    /** @brief 当該周期のF303送信候補1枚をHALメールボックスに投入。
     * @param frame GPIO適用と停止ラッチ再確認後の最新候補。
     * @return Acceptedはメールボックス受付のみ。Busy時に蓄積・再送しない。
     * @warning 送信完了監視、期限切れメールボックスの取消は上位責務。
     * @spec{PROTO-PWR-001}
     */
    CanTxSubmitResult submit(const CanFrame& frame) noexcept;

private:
    CAN_HandleTypeDef* can_{nullptr};
    F303CanSnapshot pending_{};
    bool cancelOutstanding_{false}; ///< 取消完了まで新規送信を受付けない
};
} // namespace balancing::power
