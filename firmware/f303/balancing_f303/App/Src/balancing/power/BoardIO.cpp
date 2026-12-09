#include "balancing/power/BoardIO.hpp"
#include <limits>

namespace balancing::power {
namespace {

bool consistent(const PowerOutput& request) noexcept {
    // 状態と両出力の組が承認済み状態表にない場合、GPIO適用を拒否する。
    switch (request.state) {
    case PowerState::Off:
    case PowerState::Fault:
        return !request.prechargeRequested && !request.mainRequested;
    case PowerState::Precharge:
        // BUS CHECKは主電源要求のみだが、外部報告はまだPRECHARGE。
        return request.prechargeRequested || request.mainRequested;
    case PowerState::On:
        return !request.prechargeRequested && request.mainRequested;
    }
    return false;
}

} // namespace

BoardOutput BoardIO::evaluate(const PowerOutput& request, const BoardInterlock& gate,
                             std::uint64_t nowUs) noexcept {
    const bool clockOk = !ledStarted_ || nowUs >= lastUs_;
    const bool shapeOk = consistent(request);
    const bool active = request.prechargeRequested || request.mainRequested;
    // 既定値で全ての投入を拒否する。OFF要求は停止中・未検証でも通す。
    // これは論理境界であり、IRQとの競合を解消する実際のGPIOトランザクションではない。
    const bool safe = gate.powerPinsVerified && gate.estopOk &&
                      !gate.hardwareFault && !gate.shutdownPending;
    BoardOutput out{};
    out.accepted = clockOk && shapeOk && (!active || safe);
    if (out.accepted) {
        out.prechargeOn = request.prechargeRequested;
        out.mainOn = request.mainRequested;
    }

    // 拒否された能動出力をON表示しない。表示状態はControllerの状態を変更しない。
    // 拒否時はFAULT表示。正常OFFとFAULTは電源出力が同じでも表示で区別する。
    const PowerState display = out.accepted ? request.state : PowerState::Fault;
    const std::uint32_t half = display == PowerState::Precharge ? 250000u : 100000u;
    constexpr auto maxUs = std::numeric_limits<std::uint64_t>::max();
    if (!ledStarted_ || !clockOk || display != ledState_) {
        ledStarted_ = true;
        ledState_ = display;
        ledOn_ = display != PowerState::Off;
        if (display == PowerState::Precharge || display == PowerState::Fault) {
            ledNextToggleUs_ = nowUs <= maxUs - half ? nowUs + half : maxUs;
        }
    } else if (display == PowerState::Precharge || display == PowerState::Fault) {
        // 2 Hz(半周期250 ms) / 5 Hz(半周期100 ms)。64bit剰余(__aeabi_uldivmod)を使わず位相を進める。
        if (nowUs >= ledNextToggleUs_) {
            const auto over = nowUs - ledNextToggleUs_;
            if (over < 4u * half) {
                while (nowUs >= ledNextToggleUs_) {
                    ledOn_ = !ledOn_;
                    if (ledNextToggleUs_ > maxUs - half) {
                        ledNextToggleUs_ = maxUs;
                        break;
                    }
                    ledNextToggleUs_ += half;
                }
            } else if (over <= std::numeric_limits<std::uint32_t>::max() - half) {
                const std::uint32_t steps = static_cast<std::uint32_t>(over) / half + 1u;
                if (steps & 1u) ledOn_ = !ledOn_;
                const std::uint64_t advance = static_cast<std::uint64_t>(steps) * half;
                ledNextToggleUs_ = ledNextToggleUs_ <= maxUs - advance ? ledNextToggleUs_ + advance : maxUs;
            } else {
                ledOn_ = true;
                ledNextToggleUs_ = nowUs <= maxUs - half ? nowUs + half : maxUs;
            }
        }
    }
    if (clockOk) lastUs_ = nowUs;
    out.ledOn = ledOn_;
    return out;
}

} // namespace balancing::power
