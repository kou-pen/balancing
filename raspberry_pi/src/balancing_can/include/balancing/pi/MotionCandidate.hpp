#pragma once

#include "balancing/pi/PeerState.hpp"

namespace balancing::pi {

/** @brief 速度指令候補の試験設定。既定値では全候補を拒否する。
 * @warning 上限は人工試験値のみ。実機用の値をここで確定しない。
 * @spec{BOARD-PI-001}
 */
struct MotionCandidateConfig {
    std::uint64_t maxAgeUs{};
    double maxSpeedMps{};
    double maxYawRadS{};
};

/** @brief 同一のローカル単調時計へ換算済みの新規速度入力。
 * @spec{PROTO-REMOTE-001}
 */
struct MotionInput {
    std::uint64_t generatedAtUs{};
    double speedMps{};
    double yawRadS{};
};

/** @brief 速度入力を既存Codecの人工試験用CAN候補へ変換する。
 * @warning ROS、SocketCAN、タイマー、送信機能を持たない。実機操作の許可ではない。
 * 呼出側は同一単調時計を用い、通信断や操作セッション変更時にinvalidateする。
 * STM32が中立確認と駆動可否を最終判定する。
 * @spec{BOARD-PI-001}
 * @spec{PROTO-REMOTE-001}
 */
class MotionCandidate {
public:
    /** @brief 起動時の入力境界と固定試験上限を設定。
     * @param config 固定の人工試験設定。
     * @param startedAtUs 起動境界の単調時刻 [us]。
     * @spec{BOARD-PI-001}
     */
    explicit MotionCandidate(MotionCandidateConfig config, std::uint64_t startedAtUs) noexcept;

    /** @brief 新規入力一件を検査し、許可候補ならフレームを返す。
     * @param input 生成時刻と前後速度・Yaw角速度。
     * @param state nowUsで評価済みのPeerSnapshot。
     * @param nowUs 入力評価時刻 [us]。
     * @return 候補または空。入力を保持・再送しない。
     * @spec{BOARD-PI-001}
     */
    std::optional<CanFrame> accept(const MotionInput& input, const PeerSnapshot& state,
                                  std::uint64_t nowUs) noexcept;

    /** @brief 指定時刻以前の入力を失効。過去の受理境界を後退させない。
     * @param nowUs 失効時の単調時刻 [us]。
     * @spec{BOARD-PI-001}
     */
    void invalidate(std::uint64_t nowUs) noexcept;

private:
    MotionCandidateConfig config_;
    std::uint64_t boundaryUs_;
    std::uint64_t lastNowUs_;
};

} // namespace balancing::pi
