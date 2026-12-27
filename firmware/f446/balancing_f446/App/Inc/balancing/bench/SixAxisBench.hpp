#pragma once
#include "balancing/bench/MotorBench.hpp"
#include "balancing/app/MotorCanLink.hpp"

namespace balancing {
/** @brief 隔離された6軸同時試運転の固定設定。実測値を補完しない。
 * @note 左脚A/B・右脚A/BはNm、左右車輪はA。全6軸を接続した試験専用。
 * verifiedは軸割当、拘束治具、独立遮断、許容出力・時間・送達期限の確認を表す。
 * @spec{BEHAV-001}
 * @spec{BOARD-F446-001}
 */
struct SixAxisBenchConfig {
    Rs06BusConfig rs06{};
    std::array<float,6> limits{};
    std::uint16_t pulseDurationMs{};
    std::uint64_t enableTimeoutUs{},rs06TxTimeoutUs{},wheelTxTimeoutUs{};
    bool verified{};
};
/** @brief 一周期だけの6軸要求。停止優先。前回要求を再利用しない。
 * @spec{BEHAV-001}
 */
struct SixAxisBenchOperation {
    bool start{},stop{};
    std::array<float,6> output{};
};
/** @brief 同時試運転の診断コピー。停止送達は物理停止の証明ではない。
 * @spec{BOARD-F446-001}
 */
struct SixAxisBenchSummary {
    BenchState state{BenchState::Disabled};
    MotorFeedbackSnapshot feedback{};
    std::array<Rs06MotorStatus,4> rs06{};
    bool stopDeliveryReady{};
    std::array<MotorPeriodicTxStatus,5> tx{};
};
/** @brief 2バスを排他的に所有する6軸パルス試験の共通処理。
 * @warning 通常制御/単軸ベンチとのCAN所有権共有は禁止。
 * 実機ランタイム・操作入力・独立遮断確認との結合は別途必要。
 * @spec{BEHAV-001}
 * @spec{BOARD-F446-001}
 */
class SixAxisBench final : private CanEventSink {
public:
    static bool validConfig(const SixAxisBenchConfig&) noexcept;
    SixAxisBench(CanPort& can1,CanPort& can2,SixAxisBenchConfig={}) noexcept;
    SixAxisBench(const SixAxisBench&)=delete;
    SixAxisBench& operator=(const SixAxisBench&)=delete;
    /** @brief 現周期に外部試験許可が成立した場合のみ開始・継続。
     * @warning permitは保持しない。独立した遮断・治具の成立を呼出側で確認する。
     * @spec{BEHAV-001}
     */
    BenchOperationResult poll(std::uint64_t nowUs,bool permit=false,
                              SixAxisBenchOperation operation={}) noexcept;
    void fault() noexcept;
    /** @brief 主ループで現在状態を取得する。操作応答の最終判定に使用。
     * @spec{BEHAV-001}
     */
    BenchState state() const noexcept { return state_; }
    SixAxisBenchSummary summary(std::uint64_t nowUs) const noexcept;
private:
    bool active() const noexcept;
    bool fresh(std::uint64_t now) const noexcept;
    bool stopped(std::uint64_t now) const noexcept;
    bool validOutput(const std::array<float,6>&) const noexcept;
    void stop(bool fault) noexcept;
    void onCanReceive(CanBus,CanRxTarget,const CanFrame&,std::uint64_t) noexcept override;
    void onCanTransmit(CanBus,TxToken,CanTxOutcome,std::uint64_t) noexcept override;
    void onCanPortStatus(CanBus,CanEventKind,std::uint64_t) noexcept override;
    CanPort& can1_;
    CanPort& can2_;
    const SixAxisBenchConfig config_;
    MotorService motors_;
    CanTxScheduler tx1_,tx2_;
    MotorCanLink link_;
    MotorPeriodicTx tx_;
    CanRouter router_;
    BenchState state_{BenchState::Disabled};
    std::array<float,6> output_{};
    std::optional<std::uint64_t> lastPoll_,lastRsDue_;
    std::uint64_t latestRxUs_{0}; ///< 受信イベントの最新時刻（採取後に届いた報告の評価用）
    std::uint64_t requestedAt_{},pulseAt_{},stopAt_{};
    ArmSessionId session_{};
};

/** @brief BenchDebugの固定起動選択。単軸との同時開始は禁止。
 * @spec{BOARD-F446-001}
 */
bool startCanSixAxisBench(CAN_HandleTypeDef*,CAN_HandleTypeDef*,const SixAxisBenchConfig&) noexcept;
/** @brief TIM7周期の6軸操作。毎周期の外部許可と健全なIWDG更新を要求。
 * @spec{BEHAV-001}
 */
BenchOperationResult serviceCanSixAxisBench(std::uint32_t sequence,bool permit=false,
                                          SixAxisBenchOperation operation={}) noexcept;
/** @brief 主ループ専用。起動成功時のみ取得。
 * @spec{BOARD-F446-001}
 */
std::optional<SixAxisBenchSummary> canSixAxisBenchSummary() noexcept;
}
