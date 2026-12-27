#pragma once
#include <cstdint>
#include <optional>

namespace balancing {
/** @brief 試験用ビルド専用のFAULT復帰（再起動）長押し判定。製品のCLEAR_FAULTではない。
 * FAULT中に一度離してから押し続けた場合だけ成立する。報告の途絶や時刻逆行で取り消す。
 * @spec{PROTO-PS5-001}
 */
class BenchResetHold final {
public:
    static constexpr std::uint64_t holdUs = 2000000, maximumGapUs = 100000;
    bool update(bool inFault, bool pressed, std::uint64_t atUs) noexcept
    {
        if (lastUs_ && (atUs < *lastUs_ || atUs - *lastUs_ > maximumGapUs)) cancel();
        lastUs_ = atUs;
        if (!inFault) { cancel(); return false; }
        if (!pressed) { released_ = true; since_.reset(); return false; }
        if (!released_) return false;
        if (!since_) since_ = atUs;
        if (atUs - *since_ < holdUs) return false;
        cancel();
        return true;
    }
private:
    void cancel() noexcept { released_ = false; since_.reset(); }
    bool released_{};
    std::optional<std::uint64_t> since_{}, lastUs_{};
};
}
