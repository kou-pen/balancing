// 公開されているDualSense USB入力レポート(0x01, 64バイト)の配置を想定した人工レポートで、
// 既存のDualSenseHidCodecが候補設定のまま正しく復号することを確かめる。
// 配置は公開資料に基づく想定であり、手元のコントローラでの実測ではない（Issue #233）。
// 実機で確認するまでverifiedを昇格する根拠にしない。
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "balancing/communication/usb/DualSenseProtocol.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace balancing;

namespace {
// 想定配置: [0]=0x01, [1]=LX, [2]=LY, [3]=RX, [4]=RY, [5]=L2, [6]=R2, [7]=カウンタ,
// [8]=十字キー(下位4bit)+□×○△, [9]=L1/R1/L2/R2/Create/Options/L3/R3, [10]=PS等。
constexpr std::uint8_t kLy = 2, kRx = 3, kButtons1 = 8, kButtons2 = 9;
constexpr std::uint8_t kCircle = 0x40, kOptions = 0x20;

DualSenseHidConfig candidate()
{
    DualSenseHidConfig c{};
    c.reportId = 0x01;
    c.length = 64;
    // 前方（スティックを倒す＝値が小さくなる）を正にするためinverted。
    c.forward = HidAxis{kLy, 0, 128, 255, true, 1.0f};
    c.yaw = HidAxis{kRx, 0, 128, 255, true, 1.0f};
    c.options = HidButton{kButtons2, kOptions};
    c.circle = HidButton{kButtons1, kCircle};
    c.verified = true; // 試験内の明示承認。実機設定の検証を意味しない。
    return c;
}

std::array<std::uint8_t, 64> report(std::uint8_t ly, std::uint8_t rx, std::uint8_t b1 = 0x08,
                                    std::uint8_t b2 = 0)
{
    std::array<std::uint8_t, 64> r{};
    r[0] = 0x01;
    r[1] = 128;
    r[kLy] = ly;
    r[kRx] = rx;
    r[4] = 128;
    r[kButtons1] = b1; // 十字キーのニュートラルは8
    r[kButtons2] = b2;
    return r;
}
} // namespace

int main()
{
    const DualSenseHidCodec codec{candidate()};
    assert(codec.enabled());

    // 中立。
    auto d = codec.decode(report(128, 128).data(), 64);
    assert(d && d->speedMps == 0.0f && d->yawRadS == 0.0f && !d->options && !d->circle);

    // 前に倒す（値0）で最大の正の速度、後ろ（255）で負。
    d = codec.decode(report(0, 128).data(), 64);
    assert(d && std::fabs(d->speedMps - 1.0f) < 1e-6f);
    d = codec.decode(report(255, 128).data(), 64);
    assert(d && std::fabs(d->speedMps + 1.0f) < 1e-6f);

    // 右スティックの左右がYaw。左旋回が正なので、左（値0）で正、右（255）で負。
    d = codec.decode(report(128, 0).data(), 64);
    assert(d && std::fabs(d->yawRadS - 1.0f) < 1e-6f);
    d = codec.decode(report(128, 255).data(), 64);
    assert(d && std::fabs(d->yawRadS + 1.0f) < 1e-6f);

    // 実機の静止値は127〜129付近でばらつく。復号値はごく小さいが0とは限らない
    // （不感帯はRemoteControlServiceのneutral幅で扱う）。
    d = codec.decode(report(127, 129).data(), 64);
    assert(d && std::fabs(d->speedMps) < 0.01f && std::fabs(d->yawRadS) < 0.01f);

    // ボタン: OptionsとCircleは別バイトの別ビット。他のボタンでは反応しない。
    d = codec.decode(report(128, 128, 0x08, kOptions).data(), 64);
    assert(d && d->options && !d->circle);
    d = codec.decode(report(128, 128, 0x08 | kCircle, 0).data(), 64);
    assert(d && !d->options && d->circle);
    d = codec.decode(report(128, 128, 0x08 | 0x20 | 0x10 | 0x80, 0xDF).data(), 64); // ×□△とOptions以外
    assert(d && !d->options && !d->circle);
    d = codec.decode(report(128, 128, 0x08 | kCircle, kOptions).data(), 64);
    assert(d && d->options && d->circle);

    // 長さ・レポートIDが違うものは拒否する（Bluetoothの0x31や短い報告を誤用しない）。
    assert(!codec.decode(report(128, 128).data(), 63));
    auto bad = report(128, 128);
    bad[0] = 0x31;
    assert(!codec.decode(bad.data(), 64));

    std::puts("PASS: DualSense USB 0x01 assumed layout decodes with the existing codec (unverified on hardware)");
    return 0;
}
