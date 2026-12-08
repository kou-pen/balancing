#include "balancing/device/StatusIndicatorPort.hpp"
#include <algorithm>
#include <limits>

namespace balancing {
StatusIndicatorPort::StatusIndicatorPort(const IndicatorOutputConfig& c) noexcept
    : outputs_{Led{c.pins[0]},Led{c.pins[1]},Led{c.pins[2]},Led{c.pins[3]}} {
    // 未実装チャネルは独立に除外。構築時にGPIOへ書き込まない。
    for (unsigned i=0;i<enabled_.size();++i) enabled_[i]=c.verified && c.pins[i].configured();
    summary_.configured=std::any_of(enabled_.begin(),enabled_.end(),[](bool v){return v;});
}
bool StatusIndicatorPort::setAll(const std::array<bool,4>& levels) noexcept {
    bool ok=true;
    // 1チャネル失敗で他チャネルのOFF要求を短絡しない。
    for (std::size_t i=0;i<outputs_.size();++i) {
        if (enabled_[i] && !outputs_[i].set(levels[i])) {
            ok=false;
            if (summary_.writeFailures!=std::numeric_limits<std::uint32_t>::max())
                ++summary_.writeFailures;
        }
    }
    return ok;
}
bool StatusIndicatorPort::apply(const IndicatorState& s) noexcept {
    if (!summary_.configured) return false;
    if (!s.configured) { disable(); return false; }
    if (!setAll({s.red,s.green,s.blue,s.buzzer})) {
        // 状態表示は非安全系。次回の正常要求で再試行する。
        summary_.failed=true; summary_.applied.reset();
        (void)setAll({false,false,false,false});
        return false;
    }
    summary_.failed=false;
    summary_.applied=s;
    return true;
}
void StatusIndicatorPort::disable() noexcept {
    if (!summary_.configured) return;
    summary_.failed=!setAll({false,false,false,false});
    summary_.applied.reset();
}
}
