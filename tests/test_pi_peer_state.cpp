#include "balancing/pi/PeerState.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace balancing;
using namespace balancing::protocol;
using namespace balancing::pi;
#define CHECK(x) do { if (!(x)) { std::cerr << "failed line " << __LINE__ << ": " << #x << '\n'; std::exit(1); } } while(false)

namespace {
// 人工期限 [us]。実機用の安全閾値やCAN周期ではない。
constexpr PeerTiming timing{500,100};

Incoming incoming(const std::optional<CanFrame>& frame) {
    CHECK(frame);
    const auto value = decodeIncoming(*frame,false,false);
    CHECK(value);
    return *value;
}
Incoming power(WirePowerState state, std::uint16_t seq=0) {
    return incoming(encodePowerStatus({state,0,0,seq}));
}
Incoming robot(WireRobotState state) {
    return incoming(encodeDiagnostic(RobotStatusPayload{state,WireInputSource::CanRemote,0,0,0}));
}
Incoming powerResult(PowerRequestKind kind, std::uint16_t id,
                     WirePowerState state=WirePowerState::Precharge) {
    return incoming(encodePowerResult({NodeId::Pi,kind,id,ResultCode::Accepted,state}));
}
Incoming robotResult(RemoteRequestKind kind, std::uint16_t id) {
    return incoming(encodeRemoteResult({kind,id,ResultCode::Accepted,WireRobotState::Arming}));
}
CanFrame remoteRequest(RemoteRequestKind kind,std::uint16_t id) {
    const auto value=encodeRemoteRequest({kind,id,{}});
    CHECK(value);return *value;
}
}

int main() {
    {
        // 応答の処理遅延中に次の電源状態も到着した場合、バス時刻を境界にする。
        PeerState peer(timing);
        CHECK(peer.acceptStatus(power(WirePowerState::Off),10,10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),20));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::On,1),30,60));
        peer.invalidateAt(30,60);
        CHECK(!peer.snapshot(60).powerFresh);
        CHECK(!peer.acceptStatus(power(WirePowerState::On),29,61));
        CHECK(!peer.acceptStatus(power(WirePowerState::On),30,61));
        CHECK(peer.acceptStatus(power(WirePowerState::Precharge),31,61));
        CHECK(peer.snapshot(61).powerFresh);
        CHECK(peer.snapshot(61).power->value.state==WirePowerState::Precharge);
        peer.invalidate(62);
        peer.invalidateAt(31,63);
        CHECK(!peer.acceptStatus(power(WirePowerState::On),61,63));
        CHECK(peer.acceptStatus(power(WirePowerState::Off),63,63));
    }
    {
        // 未設定期限では観測・通常応答待ちを有効化しない。
        PeerState peer;
        CHECK(!peer.acceptStatus(power(WirePowerState::On),0,0));
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,0),0));
        CHECK(peer.trackSubmitted(*emergencyStop(),0));
        CHECK(!peer.snapshot(0).powerFresh && !peer.snapshot(0).powerPending);
    }
    {
        // 各送信元は独立した最新値を保持。同じ時刻の異なるストリームは許容する。
        PeerState peer(timing);
        CHECK(peer.acceptStatus(power(WirePowerState::On,65535),10,10));
        CHECK(peer.acceptStatus(robot(WireRobotState::Disarmed),10,10));
        CHECK(!peer.acceptStatus(power(WirePowerState::Off),10,11));
        CHECK(!peer.acceptStatus(power(WirePowerState::Off),9,11));
        CHECK(!peer.acceptStatus(robot(WireRobotState::Fault),12,11));
        // F303の報告連番は再起動・周回規則が未確定なので受信時刻で扱う。
        CHECK(peer.acceptStatus(power(WirePowerState::On,0),12,12));
        CHECK(peer.snapshot(509).powerFresh && peer.snapshot(509).robotFresh);
        CHECK(peer.snapshot(510).powerFresh && !peer.snapshot(510).robotFresh);
        CHECK(!peer.snapshot(512).powerFresh);
        CHECK(peer.snapshot(512).power->value.state==WirePowerState::On);
        CHECK(!peer.acceptStatus(robot(WireRobotState::Fault),13,513));
        CHECK(peer.acceptStatus(robot(WireRobotState::Fault),514,514));
    }
    {
        PeerState peer(timing);
        CHECK(peer.acceptStatus(power(WirePowerState::Off),10,10));
        CHECK(peer.acceptStatus(robot(WireRobotState::Disarmed),10,10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,42),20));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Arm,42),20));
        // 異なる宛先の同一番号は独立。別種別・別番号・古い時刻は消費しない。
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,43),21));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::Off,42),21,21));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,43),21,21));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,42),20,21));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,42),22,21));
        CHECK(!peer.acceptResponse(Incoming{PowerResult{NodeId::F446,PowerRequestKind::On,42,
            ResultCode::Accepted,WirePowerState::On}},21,21));
        CHECK(peer.snapshot(21).powerPending && peer.snapshot(21).robotPending);
        auto result=peer.acceptResponse(powerResult(PowerRequestKind::On,42),22,22);
        CHECK(result && std::get<PowerResult>(*result).state==WirePowerState::Precharge);
        CHECK(!peer.snapshot(22).powerPending && peer.snapshot(22).robotPending);
        CHECK(peer.snapshot(22).power->value.state==WirePowerState::Off);
        CHECK(!peer.acceptStatus(powerResult(PowerRequestKind::On,42,WirePowerState::On),23,23));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,42),23,23));
        // 応答完了後も同一番号の再利用は拒否し、前進した新規番号のみ追跡する。
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,42),24));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,43),24));
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,43),24));
        auto rr=peer.acceptResponse(robotResult(RemoteRequestKind::Arm,42),25,25);
        CHECK(rr && std::get<RemoteResult>(*rr).state==WireRobotState::Arming);
        CHECK(peer.snapshot(25).robot->value.state==WireRobotState::Disarmed);
    }
    {
        // 引渡しからの絶対期限。受信が期限前でも評価が期限到達なら棄却する。
        PeerState peer(timing);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),10));
        CHECK(peer.snapshot(109).powerPending);
        CHECK(!peer.snapshot(110).powerPending);
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),109,110));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),111));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),112,112));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::On,2),113,113));
    }
    {
        // 受信欠落後に遅延した旧ONを有効化しない。
        PeerState peer(timing);
        CHECK(peer.acceptStatus(power(WirePowerState::On),10,10));
        CHECK(peer.acceptStatus(robot(WireRobotState::Balancing),10,10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),11));
        peer.invalidate(20);
        CHECK(!peer.snapshot(20).powerFresh && !peer.snapshot(20).robotFresh);
        CHECK(!peer.snapshot(20).powerPending);
        CHECK(!peer.acceptStatus(power(WirePowerState::On),20,21));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),21,21));
        CHECK(peer.acceptStatus(power(WirePowerState::Off),21,21));
        CHECK(!peer.snapshot(21).robotFresh);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),22));
        CHECK(!peer.acceptStatus(robot(WireRobotState::Balancing),19,19));
        CHECK(!peer.snapshot(22).powerFresh && !peer.snapshot(22).powerPending);
        CHECK(!peer.acceptStatus(power(WirePowerState::On),22,22));
        CHECK(peer.acceptStatus(power(WirePowerState::Off),23,23));
    }
    {
        // 状態不明でも停止候補の応答照合は可能。旧非停止応答は拒否する。
        PeerState peer(timing);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),10));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Arm,1),10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::Off,2),11));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Disarm,2),11));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),12,12));
        CHECK(!peer.acceptResponse(robotResult(RemoteRequestKind::Arm,1),12,12));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::Off,2,WirePowerState::Off),13,13));
        CHECK(peer.acceptResponse(robotResult(RemoteRequestKind::Disarm,2),13,13));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,3),14));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Arm,3),14));
        CHECK(peer.trackSubmitted(*emergencyStop(),15));
        CHECK(!peer.snapshot(15).powerPending && !peer.snapshot(15).robotPending);
        CHECK(!peer.acceptResponse(robotResult(RemoteRequestKind::Arm,3),16,16));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,3),16,16));
        CHECK(!peer.trackSubmitted(*encodePowerRequest({NodeId::F446,PowerRequestKind::On,4}),17));
        CHECK(!peer.trackSubmitted(*encodeMotionCommand({0,0}),17));
    }
    {
        // 停止前のinvalidateと引渡しが同じusでも、呼出順は明確。
        // 旧要求/観測は復活させず、新しい停止番号だけ後続応答を照合する。
        PeerState peer(timing);
        CHECK(peer.acceptStatus(power(WirePowerState::On),10,10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),11));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Arm,1),11));
        peer.invalidate(20);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::Off,2),20));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Disarm,2),20));
        CHECK(peer.snapshot(20).powerPending && peer.snapshot(20).robotPending);
        CHECK(!peer.snapshot(20).powerFresh);
        CHECK(!peer.acceptStatus(power(WirePowerState::On),20,20));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::Off,2),20,20));
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),21,21));
        CHECK(!peer.acceptResponse(robotResult(RemoteRequestKind::Arm,1),21,21));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::Off,2,WirePowerState::Off),22,22));
        CHECK(peer.acceptResponse(robotResult(RemoteRequestKind::Disarm,2),22,22));
        // 同じusの再失効は呼出順に従い、新しい待ちも必ず取り消す。
        peer.invalidate(23);
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Disarm,3),23));
        peer.invalidate(23);
        CHECK(!peer.snapshot(23).robotPending);
        CHECK(!peer.acceptResponse(robotResult(RemoteRequestKind::Disarm,3),24,24));
        CHECK(peer.trackSubmitted(remoteRequest(RemoteRequestKind::Disarm,4),24));
        CHECK(!peer.snapshot(124).robotPending);
    }
    {
        // 重複した番号が実際に下位へ渡された場合は応答の由来を識別できない。
        PeerState peer(timing);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),10));
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),11));
        CHECK(!peer.snapshot(11).powerPending);
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,1),12,12));
        // 時刻逆行で登録を拒否した場合、時刻復帰後は同じ番号を再利用できる。
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),9));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),13));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::On,2),14,14));
    }
    {
        // 16bit要求番号は65535から1へ周回できる。停止要求で旧待ちは必ず破棄する。
        PeerState peer(timing);
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,65535),10));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::Off,1),11));
        CHECK(peer.snapshot(11).powerPending);
        CHECK(!peer.acceptResponse(powerResult(PowerRequestKind::On,65535),12,12));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::Off,1,WirePowerState::Off),13,13));
        // 直近の番号再利用・逆行は過去の遅延応答誤照合を防ぐため拒否する。
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,1),14));
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,65535),15));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),16));
        peer.invalidate(17);
        CHECK(!peer.trackSubmitted(*powerRequest(PowerRequestKind::On,2),18));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::On,3),19));
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::On,3),20,20));
        CHECK(peer.trackSubmitted(*emergencyStop(),21));
    }
    {
        // uint64時刻上限でも差分方式で鮮度を評価できる。
        PeerState peer(timing);
        const auto max=std::numeric_limits<std::uint64_t>::max();
        CHECK(peer.acceptStatus(power(WirePowerState::On),max-20,max-20));
        CHECK(peer.trackSubmitted(*powerRequest(PowerRequestKind::Off,0),max-10));
        CHECK(peer.snapshot(max).powerFresh);
        CHECK(peer.acceptResponse(powerResult(PowerRequestKind::Off,0),max-1,max));
    }
    std::cout<<"Pi peer state: freshness, response matching, loss and stop cancellation PASS\n";
}
