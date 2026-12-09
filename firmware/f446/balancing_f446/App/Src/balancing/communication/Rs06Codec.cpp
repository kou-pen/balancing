#include "balancing/communication/Rs06Codec.hpp"

#include <algorithm>
#include <cmath>

namespace balancing {
namespace {
// 通信表現用レンジ。実機の安全上限・FW版の確認とは別。
constexpr float kTorqueRangeNm = 36.0f;
constexpr float kSpeedRangeRadS = 50.0f;
constexpr float kAngleRangeRad = 12.566370614359172f;
constexpr std::uint16_t kZeroRaw = 0x8000u;

constexpr float kInv65535 = 1.0f / 65535.0f;
constexpr float kAngleScaleRad = (2.0f * kAngleRangeRad) * kInv65535;
constexpr float kSpeedScaleRadS = (2.0f * kSpeedRangeRadS) * kInv65535;
constexpr float kTorqueScaleNm = (2.0f * kTorqueRangeNm) * kInv65535;
constexpr float kTorqueQuantScale = 65535.0f / (2.0f * kTorqueRangeNm);

std::uint16_t be16(const std::uint8_t* data) noexcept
{
    return static_cast<std::uint16_t>((std::uint16_t{data[0]} << 8u) | data[1]);
}

float scale(std::uint16_t raw, float minimum, float step) noexcept
{
    return minimum + static_cast<float>(raw) * step;
}

std::uint16_t quantizeTorque(float torqueNm) noexcept
{
    const float raw = (torqueNm + kTorqueRangeNm) * kTorqueQuantScale + 0.5f;
    return static_cast<std::uint16_t>(std::clamp(raw, 0.0f, 65535.0f));
}

void putBe16(std::uint8_t* data, std::uint16_t raw) noexcept
{
    data[0] = static_cast<std::uint8_t>(raw >> 8u);
    data[1] = static_cast<std::uint8_t>(raw);
}
} // namespace

std::optional<Rs06StateReport> Rs06Codec::decodeFeedback(const CanFrame& frame) noexcept
{
    // Type24は診断用報告として保持。駆動確認への使用可否はRs06Motorが判断。
    if (!frame.extended || frame.dlc != 8u || frame.id > 0x1fffffffu) return std::nullopt;
    const auto type = static_cast<std::uint8_t>(frame.id >> 24u);
    const auto motor = static_cast<std::uint8_t>(frame.id >> 8u);
    const auto mode = static_cast<std::uint8_t>((frame.id >> 22u) & 3u);
    if ((type != 2u && type != 24u) || motor == 0 ||
        mode > static_cast<std::uint8_t>(Rs06Mode::Running)) {
        return std::nullopt;
    }
    return Rs06StateReport{
        motor,
        static_cast<std::uint8_t>(frame.id),
        static_cast<Rs06Report>(type),
        static_cast<Rs06Mode>(mode),
        static_cast<std::uint8_t>((frame.id >> 16u) & 0x3fu),
        scale(be16(&frame.data[0]), -kAngleRangeRad, kAngleScaleRad),
        scale(be16(&frame.data[2]), -kSpeedRangeRadS, kSpeedScaleRadS),
        scale(be16(&frame.data[4]), -kTorqueRangeNm, kTorqueScaleNm),
        static_cast<float>(be16(&frame.data[6])) * 0.1f};
}

std::optional<CanFrame> Rs06Codec::encodeControl(
    Rs06Command command, std::uint8_t motorId, std::uint8_t hostId) noexcept
{
    // 未定義コマンドは停止へ暗黙変換しない。Type4で故障解除ビットは立てない。
    if (motorId == 0 || (command != Rs06Command::Enable && command != Rs06Command::Stop)) {
        return std::nullopt;
    }
    const bool enable = command == Rs06Command::Enable;
    CanFrame frame{};
    frame.id = (enable ? (3u << 24) : (4u << 24)) | (std::uint32_t{hostId} << 8u) | motorId;
    frame.dlc = 8u;
    frame.extended = true;
    return frame;
}

std::optional<CanFrame> Rs06Codec::encodeTorque(std::uint8_t motorId, float torqueNm) noexcept
{
    if (motorId == 0 || !std::isfinite(torqueNm) || std::fabs(torqueNm) > kTorqueRangeNm) {
        return std::nullopt;
    }
    CanFrame frame{};
    frame.id = (1u << 24) | (std::uint32_t{quantizeTorque(torqueNm)} << 8u) | motorId;
    // 純トルク指令：位置・速度中心値(0x8000)、Kp/Kdゼロ。
    putBe16(&frame.data[0], kZeroRaw);
    putBe16(&frame.data[2], kZeroRaw);
    frame.dlc = 8u;
    frame.extended = true;
    return frame;
}

std::optional<CanFrame> Rs06Codec::encodePeriodicReport(std::uint8_t motorId,
    std::uint8_t hostId,const Rs06PeriodicReportConfig& config) noexcept
{
    // Byte6=1のみ仕様で確定。ほかのバイトを推測・書換えしない。
    if (!motorId || !config.verified || !config.timeoutUs || config.enablePayload[6]!=1u)
        return std::nullopt;
    return CanFrame{(24u<<24u)|(std::uint32_t{hostId}<<8u)|motorId,
                    config.enablePayload,8u,true};
}

} // namespace balancing
