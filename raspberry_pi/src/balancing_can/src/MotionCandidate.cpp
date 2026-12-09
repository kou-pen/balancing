#include "balancing/pi/MotionCandidate.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace balancing::pi {

MotionCandidate::MotionCandidate(MotionCandidateConfig config,
                                 std::uint64_t startedAtUs) noexcept
    : config_(config), boundaryUs_(startedAtUs), lastNowUs_(startedAtUs) {}

void MotionCandidate::invalidate(std::uint64_t nowUs) noexcept {
    // 切断・操作元変更より前の入力が遅れて到着しても再利用しない。
    lastNowUs_ = std::max(lastNowUs_, nowUs);
    boundaryUs_ = std::max(boundaryUs_, lastNowUs_);
}

std::optional<CanFrame> MotionCandidate::accept(const MotionInput& input,
        const PeerSnapshot& state, std::uint64_t nowUs) noexcept {
    using namespace protocol;
    // 時計逆行を古い指令の再有効化に利用しない。
    if (nowUs < lastNowUs_) {
        invalidate(nowUs);
        return std::nullopt;
    }
    lastNowUs_ = nowUs;
    if (input.generatedAtUs <= boundaryUs_ || input.generatedAtUs > nowUs)
        return std::nullopt;
    // 新規stampは候補拒否時も消費する。状態が復帰してから同じ指令を通さない。
    boundaryUs_ = input.generatedAtUs;
    constexpr double floatMax = std::numeric_limits<float>::max();
    if (config_.maxAgeUs == 0 || nowUs - input.generatedAtUs >= config_.maxAgeUs ||
        !std::isfinite(config_.maxSpeedMps) || config_.maxSpeedMps <= 0 ||
        config_.maxSpeedMps > floatMax ||
        !std::isfinite(config_.maxYawRadS) || config_.maxYawRadS <= 0 ||
        config_.maxYawRadS > floatMax ||
        !std::isfinite(input.speedMps) || !std::isfinite(input.yawRadS) ||
        std::abs(input.speedMps) > config_.maxSpeedMps ||
        std::abs(input.yawRadS) > config_.maxYawRadS)
        return std::nullopt;

    // 保守的な人工試験条件。受理応答だけで状態成立を推定しない。
    if (!state.powerFresh || !state.robotFresh || !state.power || !state.robot ||
        state.powerPending || state.robotPending ||
        state.power->value.state != WirePowerState::On ||
        state.power->value.faultBits != 0 || state.robot->value.faultBits != 0 ||
        state.robot->value.source != WireInputSource::CanRemote)
        return std::nullopt;
    const auto robot = state.robot->value.state;
    if (robot != WireRobotState::Balancing) {
        // ARM前の中立サンプルは必要だが、非ゼロ候補はBALANCING時だけ。
        if ((robot != WireRobotState::Disarmed && robot != WireRobotState::Arming) ||
            input.speedMps != 0.0 || input.yawRadS != 0.0)
            return std::nullopt;
    }

    // ROS doubleからfloat32への丸めで上限直上の0.1等が黙って落ちないよう、float32境界で比較する。
    const auto speed = static_cast<float>(input.speedMps);
    const auto yaw = static_cast<float>(input.yawRadS);
    const auto maxSpeed = static_cast<double>(static_cast<float>(config_.maxSpeedMps));
    const auto maxYaw = static_cast<double>(static_cast<float>(config_.maxYawRadS));
    if (std::abs(static_cast<double>(speed)) > maxSpeed ||
        std::abs(static_cast<double>(yaw)) > maxYaw)
        return std::nullopt;
    // ID・DLC・バイト順はF446と同じ既存Codecを使う。
    return encodeMotionCommand({speed, yaw});
}

} // namespace balancing::pi
