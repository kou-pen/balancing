#include "balancing/app/StatusIndicator.hpp"

#include <limits>

namespace balancing {
IndicatorState StatusIndicator::update(RobotState state,const std::optional<FaultRecord>& fault,
                                      std::uint64_t nowUs) noexcept
{
    // 状態とFAULT記録のどちらかがFAULTなら表示もFAULT。これは駆動許可ではない。
    if (fault) state=RobotState::Fault;
    IndicatorState out{};
    out.state=state;
    const auto index=static_cast<std::size_t>(state);
    if (!config_.verified || index>=config_.patterns.size()) return out;
    // 時計逆行後は点滅・鳴動を再開せず、再初期化まで無効表示。
    if (lastUs_ && nowUs<*lastUs_) clockInvalid_=true;
    if (clockInvalid_) return out;
    lastUs_=nowUs;
    const auto& p=config_.patterns[index];
    if (!previous_ || *previous_!=state) {
        previous_=state;
        enteredAtUs_=nowUs;
        phase_=true;
        nextToggleUs_=p.halfPeriodUs==0u
            ? 0u
            : (nowUs<=std::numeric_limits<std::uint64_t>::max()-p.halfPeriodUs
                ? nowUs+p.halfPeriodUs
                : std::numeric_limits<std::uint64_t>::max());
    } else if (p.halfPeriodUs!=0u && nowUs>=nextToggleUs_) {
        const auto overshot=nowUs-nextToggleUs_;
        if (overshot<p.halfPeriodUs) {
            phase_=!phase_;
            nextToggleUs_=(nextToggleUs_<=std::numeric_limits<std::uint64_t>::max()-p.halfPeriodUs)
                ? nextToggleUs_+p.halfPeriodUs
                : std::numeric_limits<std::uint64_t>::max();
        } else {
            const auto toggles=overshot/p.halfPeriodUs+1u;
            if ((toggles&1u)!=0u) phase_=!phase_;
            const auto step=toggles*p.halfPeriodUs;
            nextToggleUs_=(nextToggleUs_<=std::numeric_limits<std::uint64_t>::max()-step)
                ? nextToggleUs_+step
                : std::numeric_limits<std::uint64_t>::max();
        }
    }
    const auto age=nowUs-enteredAtUs_;
    const bool phase=p.halfPeriodUs==0 || phase_;
    out.configured=true;
    out.red=phase && p.red;
    out.green=phase && p.green;
    out.blue=phase && p.blue;
    out.buzzer=age<std::uint64_t(p.beepMs)*1000u;
    return out;
}
}
