#ifdef NDEBUG
#undef NDEBUG
#endif
#include "balancing/app/BenchResetHold.hpp"
#include <cassert>
#include <cstdio>

using balancing::BenchResetHold;

namespace {
// 50ms間隔で同じ入力を与え、成立した回数を返す。
int feed(BenchResetHold& h, bool fault, bool pressed, std::uint64_t& t, std::uint64_t durationUs)
{
    int fired = 0;
    for (const auto end = t + durationUs; t <= end; t += 50000)
        fired += h.update(fault, pressed, t);
    return fired;
}
}

int main()
{
    std::uint64_t t = 0;
    BenchResetHold h;
    // 起動時や接続時から押されたままでは成立しない。
    assert(feed(h, true, true, t, 5000000) == 0);
    // 離してから2秒未満は不成立、2秒で一回だけ成立し、押し続けても再成立しない。
    assert(feed(h, true, false, t, 100000) == 0);
    assert(feed(h, true, true, t, 1900000) == 0);
    assert(feed(h, true, true, t, 3000000) == 1);
    // FAULTでない間の押下は、FAULTになっても持ち越さない。
    assert(feed(h, false, false, t, 100000) == 0);
    assert(feed(h, false, true, t, 3000000) == 0);
    assert(feed(h, true, true, t, 3000000) == 0);
    // 報告の途絶をまたいだ長押しは数えない。
    assert(feed(h, true, false, t, 100000) == 0);
    assert(feed(h, true, true, t, 1500000) == 0);
    t += 200000;
    assert(feed(h, true, true, t, 3000000) == 0);
    std::puts("PASS");
    return 0;
}
