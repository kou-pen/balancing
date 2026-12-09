#include "balancing/power/PowerController.hpp"

#include <cstdlib>
#include <iostream>
#include <limits>

using namespace balancing::power;

#define CHECK(expression) do { if (!(expression)) { \
    std::cerr << "failed line " << __LINE__ << ": " << #expression << '\n'; \
    std::exit(1); } } while (false)

// 人工の時間・電圧値。実機の閾値、負荷、MOSFET定格ではない。
constexpr PowerConfig config{true, 1.0F, 2000,10000,3000,3000,1000,5000};
PowerInputs sample(std::uint64_t time, float bus = 47.0F,
                   PowerCommand command = PowerCommand::None) {
    PowerInputs in{};
    in.command = command;
    in.estopOk = true;
    in.observationValid = true;
    in.protectionOk = true;
    in.busVoltageReady = bus >= 40.0F;
    in.batteryVoltageV = 48.0F;
    in.driveBusVoltageV = bus;
    in.observedAtUs = time;
    return in;
}
void expect(PowerOutput o, PowerState state, bool pre, bool main) {
    CHECK(o.state == state);
    CHECK(o.prechargeRequested == pre);
    CHECK(o.mainRequested == main);
}
void charging(PowerController& c) {
    expect(c.output(), PowerState::Off, false, false);
    expect(c.step(sample(0, 0.0F), 0), PowerState::Precharge, true, false);
}
void overlap(PowerController& c) {
    charging(c);
    expect(c.step(sample(1000), 1000), PowerState::Precharge, true, false);
    expect(c.step(sample(2000), 2000), PowerState::Precharge, true, false);
    expect(c.step(sample(3000), 3000), PowerState::Precharge, true, true);
}
void on(PowerController& c) {
    overlap(c);
    expect(c.step(sample(4000), 4000), PowerState::Precharge, false, true);
    expect(c.step(sample(5000), 5000), PowerState::Precharge, false, true);
    expect(c.step(sample(6000), 6000), PowerState::Precharge, false, true);
    expect(c.step(sample(7000), 7000), PowerState::On, false, true);
}

int main() {
    // 設定未検証・時間設定矛盾・非有限閾値は明示ONでも投入不可。
    for (auto bad : {PowerConfig{}, PowerConfig{true, 1.0F, 2000, 2000, 3000, 3000},
                     PowerConfig{true, std::numeric_limits<float>::quiet_NaN(), 2000,10000,3000,3000,1000,5000}}) {
        PowerController c(bad, ResetCause::BatteryConnection);
        auto out = c.step(sample(0, 0.0F, PowerCommand::On), 0);
        expect(out, PowerState::Off, false, false);
        CHECK(out.commandResult == PowerCommandResult::SafetyRejected);
    }
    {
        PowerController c(config); // 未判別/IWDGリセットでは自動起動しない。
        expect(c.output(), PowerState::Fault, false, false);
        expect(c.step(sample(0), 0), PowerState::Fault, false, false);
        auto last = sample(0, 47.0F, PowerCommand::On);
        // 同じ鮮度内の正常観測で明示ONを受理する。
        auto out = c.step(last, 1000);
        expect(out, PowerState::Precharge, true, false);
        CHECK(out.commandResult == PowerCommandResult::Accepted);
        // 開始前の観測で主FETの成立条件を進めない。
        expect(c.step(sample(0),2000), PowerState::Precharge,true,false);
        expect(c.step(sample(2500),2500), PowerState::Precharge,true,false);
    }
    {
        PowerController c(config);
        expect(c.step(sample(1000),1000),PowerState::Fault,false,false);
        auto on=sample(1000,47.0F,PowerCommand::On);
        // 鮮度期限・時刻逆行・保護NG・物理停止は従来通り拒否。
        auto unsafe=on; unsafe.protectionOk=false;
        CHECK(c.step(unsafe,2000).commandResult==PowerCommandResult::SafetyRejected);
        auto stopped=on; stopped.estopOk=false;
        CHECK(c.step(stopped,3000).commandResult==PowerCommandResult::SafetyRejected);
        CHECK(c.step(on,4000).commandResult==PowerCommandResult::SafetyRejected);
        CHECK(c.step(sample(999,47.0F,PowerCommand::On),7000).commandResult==PowerCommandResult::SafetyRejected);
        expect(c.step(sample(8000),8000),PowerState::Fault,false,false);
        CHECK(c.step(sample(8000,47.0F,PowerCommand::On),9000).commandResult==PowerCommandResult::Accepted);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        expect(c.step({}, 0), PowerState::Off, false, false);
        expect(c.step(sample(1000, 0.0F), 1000), PowerState::Precharge, true, false);
        // 閾値ちょうど、成立時間ちょうど。途中で電圧差が外れたら再計測。
        expect(c.step(sample(2000), 2000), PowerState::Precharge, true, false);
        expect(c.step(sample(3000, 46.9F), 3000), PowerState::Precharge, true, false);
        expect(c.step(sample(4000), 4000), PowerState::Precharge, true, false);
        expect(c.step(sample(5000), 5000), PowerState::Precharge, true, false);
        expect(c.step(sample(6000), 6000), PowerState::Precharge, true, true);
        // 同じ観測では切替待機を完了せず、解除前の観測をBUS READYに使わない。
        expect(c.step(sample(6000), 7000), PowerState::Precharge, true, true);
        expect(c.step(sample(8000), 8000), PowerState::Precharge, false, true);
        expect(c.step(sample(8000), 9000), PowerState::Precharge, false, true);
        expect(c.step(sample(10000), 10000), PowerState::Precharge, false, true);
        expect(c.step(sample(11000), 11000), PowerState::Precharge, false, true);
        expect(c.step(sample(12000), 12000), PowerState::On, false, true);
        CHECK(c.step(sample(13000, 47.0F, PowerCommand::On), 13000).commandResult ==
              PowerCommandResult::AlreadyInState);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        charging(c);
        // 同じサンプルを再評価しても連続成立にはならない。
        expect(c.step(sample(1000), 1000), PowerState::Precharge, true, false);
        expect(c.step(sample(1000), 2000), PowerState::Precharge, true, false);
        expect(c.step(sample(1000), 3000), PowerState::Precharge, true, false);
        expect(c.step(sample(1000), 4000), PowerState::Fault, false, false);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        charging(c);
        for (std::uint64_t t = 1000; t < 8000; t += 1000)
            expect(c.step(sample(t, 0.0F), t), PowerState::Precharge, true, false);
        expect(c.step(sample(8000), 8000), PowerState::Precharge, true, false);
        expect(c.step(sample(9000), 9000), PowerState::Precharge, true, false);
        // 完了条件と期限が同時なら期限優先。
        expect(c.step(sample(10000), 10000), PowerState::Fault, false, false);
        expect(c.step(sample(11000), 11000), PowerState::Fault, false, false);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        overlap(c);
        // 新規観測がないまま重複区間の期限に達すれば両出力OFF。
        expect(c.step(sample(3000), 4000), PowerState::Precharge, true, true);
        expect(c.step(sample(3000), 5000), PowerState::Precharge, true, true);
        expect(c.step(sample(6000), 6000), PowerState::Fault, false, false);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        overlap(c);
        auto in = sample(4000, 46.0F);
        expect(c.step(in, 4000), PowerState::Fault, false, false);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        on(c);
        auto stop = sample(8000); stop.estopOk = false;
        expect(c.step(stop, 8000), PowerState::Off, false, false);
        expect(c.step(sample(9000), 9000), PowerState::Precharge, true, false);
        auto off = c.step(sample(10000, 47.0F, PowerCommand::Off), 10000);
        expect(off, PowerState::Off, false, false);
        CHECK(off.commandResult == PowerCommandResult::Accepted);
        stop.observedAtUs = 11000;
        expect(c.step(stop, 11000), PowerState::Off, false, false);
        expect(c.step(sample(12000), 12000), PowerState::Off, false, false);
        expect(c.step(sample(13000, 47.0F, PowerCommand::On), 13000),
               PowerState::Precharge, true, false);
    }
    {
        auto cfg=config; cfg.maxOnVoltageDifferenceV=2.0f;
        PowerController c(cfg,ResetCause::BatteryConnection); on(c);
        expect(c.step(sample(8000,46),8000),PowerState::On,false,true);
        expect(c.step(sample(9000,45.9f),9000),PowerState::Fault,false,false);
        expect(c.step(sample(10000,47),10000),PowerState::Fault,false,false);
    }
    // 各能動段階でCAN ESTOP、ハード異常、ソフト異常、観測失効、通常OFFを検証。
    for (int stage = 0; stage < 4; ++stage) {
        for (int fault = 0; fault < 7; ++fault) {
            PowerController c(config, ResetCause::BatteryConnection);
            std::uint64_t t = 1000;
            if (stage == 0) charging(c);
            else if (stage == 1) { overlap(c); t = 4000; }
            else if (stage == 2) { overlap(c); c.step(sample(4000), 4000); t = 5000; }
            else { on(c); t = 8000; }
            auto in = sample(t);
            if (fault == 0) in.command = PowerCommand::EmergencyStop;
            if (fault == 1) { in.hardwareFault = true; in.command = PowerCommand::On; }
            if (fault == 2) in.protectionOk = false;
            if (fault == 3) in.observationValid = false;
            if (fault == 4) in.batteryVoltageV = std::numeric_limits<float>::infinity();
            if (fault == 5) in.command = PowerCommand::Off;
            if (fault == 6) in.observedAtUs = t + 1;
            auto out = c.step(in, t);
            expect(out, fault == 5 ? PowerState::Off : PowerState::Fault, false, false);
            expect(c.step(sample(t+1000), t+1000),
                   fault == 5 ? PowerState::Off : PowerState::Fault, false, false);
            auto off = c.step(sample(t+2000, 47.0F, PowerCommand::Off), t+2000);
            expect(off, fault == 5 ? PowerState::Off : PowerState::Fault, false, false);
            auto blocked = sample(t+3000, 47.0F, PowerCommand::On);
            blocked.estopOk = false;
            CHECK(c.step(blocked, t+3000).commandResult == PowerCommandResult::SafetyRejected);
            expect(c.step(sample(t+4000), t+4000),
                   fault == 5 ? PowerState::Off : PowerState::Fault, false, false);
            expect(c.step(sample(t+5000, 47.0F, PowerCommand::On), t+5000),
                   PowerState::Precharge, true, false);
        }
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        on(c);
        // サンプルの時刻が新しくても、観測が途中で途絶したことを隠せない。
        expect(c.step(sample(10000), 10000), PowerState::Fault, false, false);
    }
    {
        PowerController c(config, ResetCause::BatteryConnection);
        on(c);
        expect(c.step(sample(3000), 3000), PowerState::Fault, false, false);
    }
    {
        // 解除後の低電圧や許容差逸脱をONにしない。
        for (float bus : {39.0F, 46.0F}) {
            PowerController c(config, ResetCause::BatteryConnection);
            overlap(c);
            expect(c.step(sample(4000), 4000), PowerState::Precharge, false, true);
            expect(c.step(sample(5000, bus), 5000), PowerState::Fault, false, false);
        }
    }
    {
        // 電圧差が成立していてもON電圧範囲が不成立ならFAULT。
        PowerController c(config, ResetCause::BatteryConnection);
        overlap(c);
        expect(c.step(sample(4000),4000),PowerState::Precharge,false,true);
        auto in=sample(5000); in.busVoltageReady=false;
        expect(c.step(in,5000),PowerState::Fault,false,false);
    }
    {
        // 新規観測を遅延させ、期限と安定成立の同時到達で期限を優先。
        PowerController c(config, ResetCause::BatteryConnection);
        overlap(c);
        expect(c.step(sample(4000),4000),PowerState::Precharge,false,true);
        expect(c.step(sample(6000),6000),PowerState::Precharge,false,true);
        expect(c.step(sample(7000),7000),PowerState::Precharge,false,true);
        expect(c.step(sample(8000),9000),PowerState::Fault,false,false);
    }
    {
        // Stage::Offでも観測が鮮度内かつ保護正常なら同一時刻の再評価で投入受理できる。
        PowerController c(config, ResetCause::BatteryConnection);
        auto offOut = c.step(sample(1000, 47.0F, PowerCommand::Off), 1000);
        expect(offOut, PowerState::Off, false, false);
        auto sameStampOn = c.step(sample(1000, 47.0F, PowerCommand::On), 2000);
        expect(sameStampOn, PowerState::Precharge, true, false);
        CHECK(sameStampOn.commandResult == PowerCommandResult::Accepted);
    }
    std::cout << "F303 PowerController logical boundary tests PASS\n";
}
