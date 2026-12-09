#pragma once
#include "balancing/power/PowerController.hpp"
#include "balancing/communication/can/PowerBoardCodec.hpp"
#include <array>
#include <cstddef>

namespace balancing::power {

/** @brief 一周期のCAN受信スナップショット。IRQ側でデータフレームのみ採取する。
 * @warning 古いフレームを次周期に持ち越さない。容量超過/受信欠落はlostで通知。
 * @spec{PROTO-PWR-001}
 */
struct PowerCanRx {
    static constexpr std::size_t capacity = 4;
    std::array<CanFrame, capacity> frames{};
    std::size_t count{0};
    bool lost{false};
};

/** @brief F303のハードウェアフィルタ対象6 IDを直接判定する軽量復号結果。
 * @spec{PROTO-PWR-001}
 */
enum class PowerRxKind : std::uint8_t { None, EmergencyStop, Request };

/** @brief F303受信1フレームの軽量復号結果。
 * @spec{PROTO-PWR-001}
 */
struct DecodedPowerRx {
    PowerRxKind kind{PowerRxKind::None};
    protocol::PowerRequest request{};
};

/** @brief PROTO-PWR-001でF303が受信する固定6 ID（F446/PiのESTOP, OFF, ON）。
 * @spec{PROTO-PWR-001}
 */
inline constexpr std::array<std::uint32_t, 6> kF303RxCanIds{{
    (0u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Common) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::F446) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::Broadcast) << 10) | 0x001u,
    (0u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Common) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::Pi) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::Broadcast) << 10) | 0x001u,
    (1u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Power) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::F446) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::F303) << 10) | 0x002u,
    (1u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Power) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::Pi) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::F303) << 10) | 0x002u,
    (2u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Power) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::F446) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::F303) << 10) | 0x001u,
    (2u << 26) | (static_cast<std::uint32_t>(protocol::DataType::Power) << 18) |
        (static_cast<std::uint32_t>(protocol::NodeId::Pi) << 14) |
        (static_cast<std::uint32_t>(protocol::NodeId::F303) << 10) | 0x001u,
}};

/** @brief 35件線形探索を行わず、許可6 IDをswitchで直接復号する。
 * @spec{PROTO-PWR-001}
 */
DecodedPowerRx decodeF303Rx(const CanFrame& frame) noexcept;

/** @brief 内部codecで生成した送信候補。生フレームと終端分類を同時に確定する。
 * @spec{PROTO-PWR-001}
 */
class PowerTxCandidate {
public:
    // 空の配列要素は送信できない。生成は下記の型付き入口に限定する。
    PowerTxCandidate() noexcept = default;
    static std::optional<PowerTxCandidate> status(protocol::PowerStatusPayload value) noexcept;
    static std::optional<PowerTxCandidate> reply(protocol::PowerResult value) noexcept;
    static std::optional<PowerTxCandidate> emergency() noexcept;
    const CanFrame& frame() const noexcept { return frame_; }
    bool isEmergency() const noexcept { return emergency_; }
    bool isStatus() const noexcept { return status_; }
    bool isSafeStatus() const noexcept { return safeStatus_; }
private:
    PowerTxCandidate(CanFrame frame, bool emergency, bool status, bool safeStatus) noexcept
        : frame_{frame}, emergency_{emergency}, status_{status}, safeStatus_{safeStatus} {}
    CanFrame frame_{};
    bool emergency_{}, status_{}, safeStatus_{};
};

/** @brief 当該周期の論理出力と送信候補。送信完了を意味しない。
 * @warning GPIO適用と緊急遮断ラッチ照合後に送信する。古い候補を蓄積しない。
 * @spec{PROTO-PWR-001}
 */
struct PowerCanOutput {
    PowerOutput power{};
    std::optional<PowerTxCandidate> emergency{};
    std::optional<PowerTxCandidate> status{};
    std::array<PowerTxCandidate, PowerCanRx::capacity> replies{};
    std::size_t replyCount{0};
};

/** @brief 電源CAN v1の受信集約、操作応答、周期報告。HAL非依存。
 * @spec{PROTO-PWR-001}
 */
class PowerCan {
public:
    /** @brief 受信を集約しControllerを一度だけ実行する。
     * @param controller 唯一の電源状態所有者。
     * @param inputs 同周期の観測。ローカル遮断イベントも優先する。
     * @param rx 当該周期の受信バッチ。
     * @param nowUs 単調時計 [us]。
     * @return 論理出力と送信候補。実送信は外部の責務。
     * @spec{BOARD-F303-001}
     * @spec{PROTO-PWR-001}
     */
    PowerCanOutput step(PowerController& controller, PowerInputs inputs,
                        const PowerCanRx& rx, std::uint64_t nowUs) noexcept;
    /** @brief 未適用出力に基づく送信候補を破棄した後、次周期に状態報告を再生成する。
     * @spec{PROTO-PWR-001}
     */
    void invalidateStatus() noexcept;
    /** @brief 未送信の物理停止通知を次周期に再生成する。受信ESTOPは反射しない。
     * @spec{PROTO-PWR-001}
     */
    void rearmEmergency() noexcept { emergencyPending_ = true; }
private:
    bool statusIssued_{false};
    std::uint64_t lastStatusUs_{0};
    PowerState lastStatusState_{PowerState::Off};
    std::uint16_t sequence_{0};
    bool estopWasOk_{true};
    bool emergencyPending_{};
};

} // namespace balancing::power
