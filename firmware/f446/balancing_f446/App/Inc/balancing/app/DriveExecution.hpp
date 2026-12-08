#pragma once
#include "balancing/app/ApplicationObservation.hpp"
#include "balancing/app/MotorCanLink.hpp"
#include "balancing/communication/can/MotorFramePlan.hpp"
#include "balancing/communication/can/CanTxScheduler.hpp"

namespace balancing {

/** @brief 駆動送達監視の明示期限。既定0は非駆動。
 * @spec{PROTO-RS06-001}
 * @spec{PROTO-C620-001}
 */
struct DriveExecutionConfig {
    std::uint64_t rs06TxTimeoutUs{}, c620TxTimeoutUs{};
};

/** @brief 共通周期の結果。フレームは数学fixtureのプレビュー。
 * @spec{BOARD-F446-001}
 */
struct DriveExecutionResult {
    ControlTickResult control{};
    std::optional<MotorFramePreview> frames{};
    bool outputInhibited{true};
};

/** @brief 状態機械とモータ送信を接続する共通周期実行。
 * @note 通常構築ではフレーム生成なし、StopAllとゼロのみ。実機非ゼロ出力は未接続。
 * @spec{BEHAV-001}
 * @spec{BOARD-F446-001}
 */
class DriveExecution final {
public:
    /** @brief 起動時固定の数学フレーム生成境界。通常運転からは渡さない。
     * @spec{BOARD-F446-001}
     */
    using Compose=MotorFramePreview(*)(const RobotSequenceResult&,const MotorCommandPreview&) noexcept;
    /** @brief 既存所有者を借用する。生成関数なしなら停止専用。
     * @spec{BOARD-F446-001}
     */
    DriveExecution(RobotSequence&,MotorService&,MotorCanLink&,
                   CanTxScheduler&,CanTxScheduler&,DriveExecutionConfig={},Compose=nullptr) noexcept;
    /** @brief 周期を一度だけ評価し、現在の要求と送信を接続。
     * @spec{BEHAV-001}
     */
    DriveExecutionResult step(ControlCycle&,const ApplicationObservation&,ControlTickInput) noexcept;
    /** @brief 新周期指令を増やさず保留送信を進める。
     * @spec{BOARD-F446-001}
     */
    void poll(std::uint64_t nowUs) noexcept;
    /** @brief 照合済み終端のみ配送。
     * @spec{BOARD-F446-001}
     */
    void onTxTerminal(CanBus,TxToken,CanTxOutcome,std::uint64_t atUs) noexcept;
    /** @brief 既存停止専用の診断コピー。
     * @spec{BOARD-F446-001}
     */
    StopOutputSummary stopSummary() const noexcept;
    /** @brief 生成境界の結合有無。運転許可ではない。
     * @spec{BOARD-F446-001}
     */
    bool hasDrivePath() const noexcept { return compose_!=nullptr; }
private:
    void withdraw() noexcept;
    bool queue(CanBus,const MotorFramePreview&,std::uint64_t nowUs) noexcept;
    void service(CanBus,std::uint64_t nowUs) noexcept;
    FaultFlags txFaults(std::uint64_t nowUs) const noexcept;
    void fault(FaultFlags) noexcept;
    bool acceptStopCycle(const ApplicationObservation&,std::uint64_t nowUs) noexcept;
    RobotSequence& sequence_;
    MotorService& motors_;
    MotorCanLink& link_;
    MotorPeriodicTx tx_;
    DriveExecutionConfig config_;
    Compose compose_;
    std::optional<std::uint64_t> activeSince_{},lastRsDue_{},lastTick_{};
    std::optional<CycleTicket> lastTicket_{};
    std::optional<std::uint64_t> lastGeneration_{},lastClock_{};
    FaultFlags pending_{FaultFlags::None},outputFaults_{FaultFlags::None};
    bool active_{false},configured_{false},cycleSeen_{false};
};

/** @brief 通常・非駆動・明示駆動の共通実行所有者。起動設定の選択は呼出側に残す。
 * @note 生成関数なしの結合は停止専用。実機用許可や人工設定を自身で作らない。
 * @spec{BOARD-F446-001}
 */
class DriveRuntimeExecution final {
public:
    /** @brief 同じCAN所有者への一回限りの結合。既存の構成を上書きしない。
     * @param sequence 運転状態機械。
     * @param motors モータ集合。
     * @param link セッション送信所有者。
     * @param can1 CAN1周期送信所有者。
     * @param can2 CAN2周期送信所有者。
     * @param config 駆動送達監視期限。
     * @param compose 許可済みフレーム生成境界。nullptrは停止専用。
     * @return 初回結合に成功した場合true。
     * @spec{BOARD-F446-001}
     */
    bool bind(RobotSequence& sequence,MotorService& motors,MotorCanLink& link,
              CanTxScheduler& can1,CanTxScheduler& can2,
              DriveExecutionConfig config={},DriveExecution::Compose compose=nullptr) noexcept;
    /** @brief CANと結合済みか。駆動許可とは別。
     * @spec{BOARD-F446-001}
     */
    bool bound() const noexcept { return execution_.has_value(); }
    /** @brief 同一周期の操作・推定・状態遷移・送信を一度だけ実行。
     * @param cycle 制御周期の所有者。
     * @param sequence 現在の状態機械。
     * @param remote 操作量の所有者。
     * @param observation 当該周期の観測。
     * @param input 呼出側で評価した周期入力と安全条件。
     * @return 当該周期の実行結果。呼出側が必要な値だけを保持する。
     * @warning 機構安全や校正の判定は呼出側の責務。未結合時は非駆動。
     * @spec{BEHAV-001}
     */
    DriveExecutionResult step(ControlCycle& cycle,RobotSequence& sequence,RemoteControlService& remote,
                           ApplicationObservation& observation,ControlTickInput input) noexcept;
    /** @brief 周期後に操作量を確定。駆動周期で更新済みなら二重更新しない。
     * @param sequence 現在の運転状態。
     * @param remote 操作量の所有者。
     * @param observation 当該周期の観測。
     * @param nowUs 単調時計時刻 [us]。
     * @spec{BOARD-F446-001}
     */
    void finishCycle(RobotSequence& sequence,RemoteControlService& remote,
                     ApplicationObservation& observation,std::uint64_t nowUs) noexcept;
    /** @brief 背景処理。新しい周期を生成しない。
     * @spec{BOARD-F446-001}
     */
    void poll() noexcept;
    /** @brief 照合済み終端を共通所有者へ渡す。
     * @spec{BOARD-F446-001}
     */
    void onTxTerminal(CanBus,TxToken,CanTxOutcome,std::uint64_t) noexcept;
    /** @brief 無効時刻も駆動判定へ伝える経路があるか。
     * @spec{BOARD-F446-001}
     */
    bool handlesInvalidTiming() const noexcept { return execution_ && execution_->hasDrivePath(); }
private:
    std::optional<DriveExecution> execution_;
};
}
