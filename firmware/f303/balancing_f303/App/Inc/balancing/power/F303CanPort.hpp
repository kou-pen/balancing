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

/** @brief メールボックス終端の観測。ビット0〜2が各メールボックス。
 * @note expiredは期限切れ検出、cancelledは取消終端。送信成功とは区別する。
 * @spec{PROTO-PWR-001}
 */
struct F303TxEvents {
    std::uint32_t completed{};
    std::uint32_t failed{};
    std::uint32_t cancelled{};
    std::uint32_t expired{};
    bool emergencyLost{}; ///< 受付済み停止通知の取消/失敗/期限超過
    bool statusLost{}; ///< 状態報告を再生成する必要あり
    bool recovering{}; ///< 旧メールボックスの取消終端待ち
    bool unusable{false}; ///< 終端帰属不明・取消異常。HAL正常かつ全メールボックス空まで送信禁止
};

/** @brief F303のbxCANと共通電源Codecの境界。GPIO操作は所有しない。
 * @warning configureは停止中のみ。capture/take/markRxLost/blocksCommit/cancelPending/submitは呼出側がIRQ排他する。
 *          実機接続には即時遮断ラッチ、期限値の確定、エラー復旧が別途必要。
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
     * @param txDeadlineMs 受付から終端観測までの上限 [ms]。2ms未満/半周以上は拒否。実機値は未確定。
     * @return 全処理が成功した場合true。開始失敗時はDeInitし、再初期化まで使用不可。
     * @warning 実機での呼出は安全遮断・GPIO接続確認後のみ。既定起動では呼ばない。
     * @spec{BOARD-F303-001}
     * @spec{PROTO-PWR-001}
     */
    bool start(std::uint32_t txDeadlineMs) noexcept;

    /** @brief FIFO0の最大3フレームを採取。停止はバッチ容量に依存せず記録。
     * @warning IRQから呼ぶ場合も上位制御やGPIO操作を行わない。
     * @spec{PROTO-PWR-001}
     */
    void capture() noexcept;

    /** @brief FIFO欠落・バスエラーの通知を次のスナップショットに反映。
     * @spec{PROTO-PWR-001}
     */
    void markRxLost() noexcept { pending_.rx.lost = true; }
    /** @brief BOFの現在値とHAL履歴を確認し、旧TXを直ちに取消す。IRQ排他で使用。
     * @spec{PROTO-PWR-001}
     */
    void observeBusOff() noexcept;

    /** @brief CANエラーIRQからの通知を処理し、sticky FIFO0オーバーランを消費してBOFを確認する。
     * @spec{PROTO-PWR-001}
     */
    void onError() noexcept;

    /** @brief 一度だけ消費する周期入力。新規受信と排他して呼ぶ。
     * @spec{PROTO-PWR-001}
     */
    F303CanSnapshot take() noexcept;

    /** @brief 未処理停止イベントまたはFIFO残留の有無。IRQ排他下で使用する。
     * @spec{PROTO-PWR-001}
     */
    bool blocksCommit() const noexcept;

    /** @brief 採取済みの明示停止要求。IRQ排他下で参照し消費しない。
     * @spec{PROTO-PWR-001}
     */
    bool shutdownPending() const noexcept { return pending_.shutdown != PowerCommand::None; }
    /** @brief 通信異常や未読受信がなく、保留中の停止がCAN OFFまたはなしの場合true。
     * @spec{PROTO-PWR-001}
     */
    bool onlyOffOrNothingPending() const noexcept;
    bool offPending() const noexcept { return pending_.shutdown == PowerCommand::Off; }

    /** @brief 監視中のTXメールボックスまたは通信回復状態が残っているか。
     * @spec{PROTO-PWR-001}
     */
    bool hasActiveTx() const noexcept {
        return recovering_ || txUnusable_ || tx_[0].active || tx_[1].active || tx_[2].active;
    }

    /** @brief 既存メールボックスへの取消要求。取消完了とは区別する。
     * @spec{PROTO-PWR-001}
     */
    void cancelPending() noexcept;
    /** @brief 停止時は能動状態を表す報告・旧操作応答のみ取消し、停止通知は保持。
     * @spec{PROTO-PWR-001}
     */
    void cancelForShutdown() noexcept;

    /** @brief HAL tick基準でTX終端と期限を回収する。周期通知なしでも呼ぶ。
     * @return 前回回収以降の終端イベント。IRQ排他下で使用する。
     * @spec{PROTO-PWR-001}
     */
    F303TxEvents serviceTx() noexcept;

    /** @brief 当該周期の内部codec生成済み候補1枚をHALメールボックスに投入。
     * @param candidate 型付きcodecから生成された候補。
     * @return Acceptedはメールボックス受付のみ。Busy時に蓄積・再送しない。
     * @warning このポートが唯一のTX所有者であること。TME割込は使用しない。
     * @spec{PROTO-PWR-001}
     */
    CanTxSubmitResult submit(const PowerTxCandidate& candidate) noexcept;

private:
    CAN_HandleTypeDef* can_{nullptr};
    F303CanSnapshot pending_{};
    struct TxSlot {
        bool active{};
        bool cancelling{};
        std::uint32_t acceptedMs{};
        std::uint32_t cancelAtMs{};
        bool emergency{};
        bool status{};
        bool safeStatus{};
    };
    std::array<TxSlot,3> tx_{};
    F303TxEvents events_{};
    std::uint32_t deadlineMs_{};
    bool txUnusable_{false};
    bool recovering_{};
    std::uint32_t recoveryAtMs_{};
    CanTxSubmitResult submitValidated(const CanFrame& frame, bool emergency, bool status, bool safeStatus) noexcept;
    void beginRecovery() noexcept;
    bool finishRecovery() noexcept;
    void reconcileMailbox(unsigned index, std::uint32_t now) noexcept;
    void inspectTx() noexcept;
    void requestCancel(std::uint32_t mask) noexcept;
};
} // namespace balancing::power
