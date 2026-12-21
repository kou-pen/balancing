// F303電源保護値・タイミング案(docs/development/f303-power-threshold-proposal-20261221.md)の
// ホスト検証。案は未承認で、FW・設定には反映していない。電圧換算は同日の実機2点測定の暫定値、
// 電流は人工fixture(IMON未校正)。実機の保護・導通・遮断性能の証拠ではない。
#include "balancing/power/PowerMonitor.hpp"

#include <cstdlib>
#include <iostream>

using namespace balancing::power;
#define CHECK(x) do { if (!(x)) { std::cerr << "failed line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while (false)

// 電圧: VBAT 46.3 V/3016.5 count、DRIVE_BUS 46.2 V/2994 count から求めた暫定換算(2点のみ)。
// 電流: 人工fixture。count*0.25-10 [A]。IMONの換算ではない。
constexpr float kBatteryScale = 0.0153489F;
constexpr float kBusScale = 0.0154309F;
constexpr PowerMonitorConfig kMonitor{true,
    {0, 4095, kBatteryScale, 0.0F}, {0, 4095, kBusScale, 0.0F}, {0, 4095, 0.25F, -10.0F},
    37.0F, 52.0F, 34.0F, 52.0F, 5.0F, 100000, 5000, 0.5F};
// 差2.0 V、安定50 ms、期限2 s、重複200 ms(待機20 ms)、BUS CHECK 200 ms、ON中の差3.0 V、観測期限5 ms。
constexpr PowerConfig kPower{true, 2.0F, 50000, 2000000, 200000, 5000, 20000, 200000, 3.0F, true};

PowerAdcSample sample(std::uint64_t t, unsigned battery, unsigned bus, unsigned current = 40) {
    return {true, static_cast<std::uint16_t>(battery), static_cast<std::uint16_t>(bus),
            static_cast<std::uint16_t>(current), t};
}
PowerOutput step(PowerController& c, PowerMonitor& m, PowerAdcSample s,
                 PowerCommand cmd = PowerCommand::None) {
    const auto obs = m.evaluate(s, c.output().state, s.observedAtUs);
    PowerInputs in{};
    in.command = cmd; in.estopOk = true; in.busVoltageReady = obs.busVoltageReady;
    in.observationValid = obs.valid; in.protectionOk = obs.protectionOk;
    in.batteryVoltageV = obs.batteryVoltageV; in.driveBusVoltageV = obs.driveBusVoltageV;
    in.observedAtUs = obs.observedAtUs;
    return c.step(in, s.observedAtUs);
}
bool safe(unsigned battery, unsigned bus, PowerState state) {
    PowerMonitor m(kMonitor);
    const auto o = m.evaluate(sample(1000, battery, bus), state, 1000);
    return o.valid && o.protectionOk;
}
// 1 msごとに評価。バスはプリチャージまたはメインの要求中だけ busCount に達し、両方なしなら0。
// 戻り値: ONに到達した時刻[ms](到達しなければ0)。finalに最終状態を返す。
unsigned simulate(unsigned busCount, unsigned maxMs, PowerOutput& final) {
    PowerMonitor m(kMonitor); PowerController c(kPower, ResetCause::BatteryConnection);
    PowerOutput out = c.output();
    unsigned onAt = 0;
    for (unsigned ms = 1; ms <= maxMs; ++ms) {
        const bool driven = out.prechargeRequested || out.mainRequested;
        const auto s = sample(static_cast<std::uint64_t>(ms) * 1000u, 3015, driven ? busCount : 0u);
        out = step(c, m, s, ms == 1 ? PowerCommand::On : PowerCommand::None);
        if (onAt == 0 && out.state == PowerState::On) onAt = ms;
    }
    final = out;
    return onAt;
}
int main() {
    CHECK(PowerMonitor::validConfig(kMonitor));
    {   // 実機の2点: VBAT 3015 count、DRIVE_BUS 2994 count。
        PowerMonitor m(kMonitor);
        const auto o = m.evaluate(sample(1000, 3015, 2994), PowerState::On, 1000);
        CHECK(o.valid && o.protectionOk && o.busVoltageReady);
        CHECK(o.batteryVoltageV > 46.2F && o.batteryVoltageV < 46.4F);
        CHECK(o.driveBusVoltageV > 46.1F && o.driveBusVoltageV < 46.3F);
    }
    // 電池電圧・バス電圧の上下限(全状態で保護)。36.9 V NG、37.1 V OK、51.9 V OK、電池52.1 V NG、バス52.2 V NG。
    for (auto st : {PowerState::Off, PowerState::Precharge, PowerState::On, PowerState::Fault}) {
        CHECK(!safe(2404, 2400, st));
        CHECK(safe(2420, 2420, st));
        CHECK(safe(3380, 3350, st));
        CHECK(!safe(3395, 3350, st));
        CHECK(!safe(3380, 3385, st));
    }
    // バス下限34 VはON中のみ。ONで33.8 V NG、34.2 V OK。OFF/Precharge/Faultでは低バスを正常扱い。
    CHECK(!safe(3015, 2190, PowerState::On));
    CHECK(safe(3015, 2215, PowerState::On));
    CHECK(safe(3015, 0, PowerState::Off) && safe(3015, 0, PowerState::Precharge) && safe(3015, 0, PowerState::Fault));
    {   // 観測期限5 ms: 5 ms経過で失効。
        PowerMonitor m(kMonitor);
        CHECK(m.evaluate(sample(0, 3015, 2994), PowerState::Off, 4999).valid);
        CHECK(!m.evaluate(sample(0, 3015, 2994), PowerState::Off, 5000).valid);
    }
    {   // 実機基準の立上り(バスは1 ms以内にVBAT付近)。ONへは安定50 ms＋重複・切替・BUS CHECKで到達。
        PowerOutput f{};
        const unsigned onAt = simulate(2994, 500, f);
        CHECK(onAt >= 50 && onAt <= 400);
        CHECK(f.state == PowerState::On && !f.prechargeRequested && f.mainRequested);
    }
    {   // DC-DC起動でバスが約30 V(1944 count)で止まる想定。差>2.0 Vで安定せず、期限2 sでFAULT・両出力OFF。
        PowerOutput f{};
        const unsigned onAt = simulate(1944, 2500, f);
        CHECK(onAt == 0);
        CHECK(f.state == PowerState::Fault && !f.prechargeRequested && !f.mainRequested);
    }
    {   // 途中の電圧不足(40 V = 2592 count)でも、同様に期限でFAULT。
        PowerOutput f{};
        CHECK(simulate(2592, 2500, f) == 0);
        CHECK(f.state == PowerState::Fault && !f.mainRequested);
    }
    return 0;
}
