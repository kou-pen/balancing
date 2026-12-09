#include "balancing/pi/MotionCandidate.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

using namespace balancing;
using namespace balancing::pi;
using namespace balancing::protocol;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL line " << __LINE__ << ": " << #x << '\n'; return EXIT_FAILURE; } } while (false)

int main() {
    // 人工上限・人工時計。実機速度や許可条件として使わない。
    const MotionCandidateConfig config{100000, 1.0, 2.0};
    PeerSnapshot s;
    s.power = StatusSample<PowerStatusPayload>{{WirePowerState::On,0,0,1},10};
    s.robot = StatusSample<RobotStatusPayload>{{WireRobotState::Balancing,WireInputSource::CanRemote,0,0,0},10};
    s.powerFresh = s.robotFresh = true;

    MotionCandidate disabled({}, 100);
    CHECK(!disabled.accept({101,0,0},s,101));

    // 既存wire codecと固定ID、DLC、バイト配置を独立に照合する。
    MotionCandidate gate(config,100);
    auto frame = gate.accept({101,0.5,-1.0},s,102);
    CHECK(frame && frame->extended && frame->id == 0x0880C401 && frame->dlc == 8);
    CHECK(frame->data[0]==0x3f && frame->data[1]==0 && frame->data[2]==0 && frame->data[3]==0);
    CHECK(frame->data[4]==0xbf && frame->data[5]==0x80 && frame->data[6]==0 && frame->data[7]==0);
    auto decoded = decodeMotionCommand(*frame);
    CHECK(decoded && decoded->forwardVelocityMps==0.5f && decoded->yawRateRadS==-1.0f);

    CHECK(!gate.accept({101,0,0},s,103)); // 同じstampは再利用しない。
    CHECK(!gate.accept({104,0,0},s,103)); // 未来の入力を受けない。
    CHECK(!gate.accept({103,0,0},s,100103)); // 期限ちょうどで失効。
    CHECK(!gate.accept({100102,0,0},s,100102)); // 時計逆行。
    CHECK(!gate.accept({100103,0,0},s,100104)); // 逆行前のキュー。
    CHECK(gate.accept({100104,-1.0,2.0},s,100104));
    gate.invalidate(100200);
    CHECK(!gate.accept({100199,0,0},s,100201));

    // 無効値・上限・float32境界。0.1等の設定上限ちょうどはfloat32丸めで落とさない。
    CHECK(!gate.accept({100201,1.001,0},s,100201));
    CHECK(!gate.accept({100202,0,-2.001},s,100202));
    CHECK(!gate.accept({100203,std::numeric_limits<double>::quiet_NaN(),0},s,100203));
    CHECK(!gate.accept({100204,0,std::numeric_limits<double>::infinity()},s,100204));
    MotionCandidate rounding({100000,0.1,2},100);
    CHECK(rounding.accept({101,0.1,0},s,101));
    CHECK(!rounding.accept({102,0.100001,0},s,102));
    MotionCandidate tooWide({100000,std::numeric_limits<double>::max(),2},100);
    CHECK(!tooWide.accept({101,0,0},s,101));

    // 状態・操作元の全組合せ。中立サンプルの候補をARM前から許す。
    std::uint64_t tick=100300;
    for(unsigned power=0;power<4;++power) {
        for(unsigned robot=0;robot<4;++robot) {
            for(unsigned source=0;source<2;++source) {
                s.power->value.state=static_cast<WirePowerState>(power);
                s.robot->value.state=static_cast<WireRobotState>(robot);
                s.robot->value.source=static_cast<WireInputSource>(source);
                ++tick;
                CHECK(static_cast<bool>(gate.accept({tick,0,0},s,tick)) ==
                      (power==2 && robot!=3 && source==1));
                ++tick;
                CHECK(static_cast<bool>(gate.accept({tick,0.5,-1.0},s,tick)) ==
                      (power==2 && robot==2 && source==1));
            }
        }
    }
    s.power->value.state=WirePowerState::On;
    s.robot->value.state=WireRobotState::Balancing;
    s.robot->value.source=WireInputSource::CanRemote;
    s.powerFresh=false; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.powerFresh=true;
    CHECK(!gate.accept({tick,0,0},s,tick)); // 状態回復後の旧入力。
    s.robotFresh=false; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.robotFresh=true;
    s.powerPending=true; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.powerPending=false; s.robotPending=true; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.robotPending=false; s.power->value.faultBits=1; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.power->value.faultBits=0; s.robot->value.faultBits=1; ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    s.robot->value.faultBits=0; ++tick;
    CHECK(gate.accept({tick,0,0},s,tick));
    s.robot.reset(); ++tick;
    CHECK(!gate.accept({tick,0,0},s,tick));
    std::cout << "PASS motion candidate wire format, freshness, bounds and state matrix\n";
}
