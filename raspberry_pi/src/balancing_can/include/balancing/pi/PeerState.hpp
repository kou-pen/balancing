#pragma once

#include "balancing/pi/CanPeer.hpp"

namespace balancing::pi {

/** @brief Piのローカル単調時計で判定する期限 [us]。
 * 0は未設定として受理しない。実機値は通信試験後に設定する。
 * @spec{BOARD-PI-001}
 */
struct PeerTiming {
    std::uint64_t statusMaxAgeUs{};
    std::uint64_t responseMaxAgeUs{};
};

/** @brief 受信内容とポート側採取時刻 [us]。freshはsnapshot時点の評価。
 * @spec{BOARD-PI-001}
 */
template<class T>
struct StatusSample {
    T value;
    std::uint64_t receivedAtUs;
};

struct PeerSnapshot {
    std::optional<StatusSample<protocol::PowerStatusPayload>> power{};
    std::optional<StatusSample<protocol::RobotStatusPayload>> robot{};
    bool powerFresh{};
    bool robotFresh{};
    bool powerPending{};
    bool robotPending{};
};

/** @brief 操作受理結果のみ。電源・運転状態報告の代用ではない。
 * @spec{PROTO-PWR-001}
 * @spec{PROTO-REMOTE-001}
 */
using MatchedResponse = std::variant<protocol::PowerResult, protocol::RemoteResult>;

/** @brief Piの状態鮮度・要求照合を保持するROS非依存の単一所有者。
 * @warning CAN送信や操作許可を実行しない。呼出側は単一スレッドで扱い、
 * 時刻に同一の単調時計を用いる。CAN v1は再起動前の要求との識別を保証しない。
 * @spec{BOARD-PI-001}
 */
class PeerState {
public:
    /** @brief 固定期限で初期化。既定値では状態・応答を有効化しない。
     * @spec{BOARD-PI-001}
     */
    explicit PeerState(PeerTiming timing = {}) noexcept : timing_(timing) {}

    /** @brief CanPeerで復号済みの状態報告を受理する。
     * @param incoming 復号済みデータ。操作応答は対象外。
     * @param receivedAtUs 受信元が記録したローカル単調時刻 [us]。
     * @param nowUs 評価時刻 [us]。
     * @return 有効な新規報告を保存した場合のみtrue。
     * @spec{BOARD-PI-001}
     */
    bool acceptStatus(const Incoming& incoming, std::uint64_t receivedAtUs,
                      std::uint64_t nowUs) noexcept;

    /** @brief 下位層へ引き渡した操作候補を記録する。
     * @param frame 既存CodecのPi発操作候補。
     * @param nowUs 引渡し時の単調時刻 [us]。物理TX完了時刻ではない。
     * @return 照合対象として登録した場合true。ESTOPには応答待ちを作らない。
     * @warning 送信許可のAPIではない。非停止要求は宛先ごとに一件のみ、
     * 停止要求は既存待ちを破棄する。同一宛先では16bitモジュラ前進窓
     * (`1 <= (uint16_t)(id - lastId) < 0x8000`) に含まれる番号のみ受理し、
     * 65535→0の周回を許容しつつ直近番号の再利用による遅延応答誤照合を防ぐ。
     * 呼出側は登録失敗でも停止送信を妨げないこと。
     * @spec{PROTO-PWR-001}
     * @spec{PROTO-REMOTE-001}
     */
    bool trackSubmitted(const CanFrame& frame, std::uint64_t nowUs) noexcept;

    /** @brief 宛先・種別・要求番号・受信時刻・期限が一致する一回限りの応答。
     * @return 照合済み結果。不一致や期限切れは空。状態報告は変更しない。
     * @spec{PROTO-PWR-001}
     * @spec{PROTO-REMOTE-001}
     */
    std::optional<MatchedResponse> acceptResponse(const Incoming& incoming,
                      std::uint64_t receivedAtUs, std::uint64_t nowUs) noexcept;

    /** @brief CAN受信連続性の喪失時に鮮度と応答待ちを失効させる。
     * @param nowUs 欠落を検出した単調時刻 [us]。同時刻以前の遅延報告を拒否する。
     * @spec{BOARD-PI-001}
     */
    void invalidate(std::uint64_t nowUs) noexcept;
    /** @brief 一致応答の受信境界で失効する。処理時刻より前の後続状態を受理可能。
     * @spec{BOARD-PI-001}
     */
    void invalidateAt(std::uint64_t receivedAtUs,std::uint64_t nowUs) noexcept;

    /** @brief 状態の生値と鮮度を返す。期限ちょうどは失効。
     * @warning 旧値が残っていてもfresh=falseなら操作条件に使用しない。
     * @spec{BOARD-PI-001}
     */
    PeerSnapshot snapshot(std::uint64_t nowUs) const noexcept;

private:
    struct Pending {
        std::uint16_t kind;
        std::uint16_t id;
        std::uint64_t submittedAtUs;
    };
    struct Endpoint {
        std::optional<Pending> pending{};
        std::optional<std::uint16_t> lastId{};
    };

    bool advance(std::uint64_t nowUs) noexcept;
    bool recent(std::uint64_t atUs, std::uint64_t nowUs,
                std::uint64_t maxAgeUs) const noexcept;
    bool pendingFresh(const Endpoint& endpoint, std::uint64_t nowUs) const noexcept;
    bool registerRequest(Endpoint& endpoint, std::uint16_t kind,
                         std::uint16_t id, bool stop, std::uint64_t nowUs) noexcept;
    bool match(Endpoint& endpoint, std::uint16_t kind, std::uint16_t id,
               std::uint64_t receivedAtUs, std::uint64_t nowUs) noexcept;

    PeerTiming timing_;
    std::optional<std::uint64_t> lastNow_{};
    std::optional<std::uint64_t> invalidatedAt_{};
    std::optional<StatusSample<protocol::PowerStatusPayload>> power_{};
    std::optional<StatusSample<protocol::RobotStatusPayload>> robot_{};
    Endpoint powerRequest_{};
    Endpoint robotRequest_{};
};

} // namespace balancing::pi
