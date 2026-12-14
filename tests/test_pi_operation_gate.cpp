#include "balancing/pi/OperationGate.hpp"
#include <cstdlib>
#include <iostream>

using namespace balancing;
using namespace balancing::pi;
using namespace balancing::protocol;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL line " << __LINE__ << ": " << #x << '\n'; return EXIT_FAILURE; } } while (false)

int main() {
    // 人工の状態組合せ。実機のFAULT解除・ARM安全条件の代用ではない。
    PeerSnapshot s;
    for (auto op : {Operation::PowerOff, Operation::Disarm, Operation::EmergencyStop}) {
        CHECK(operationRejection(op, 0, s) == nullptr);
        CHECK(operationRejection(op, 1, s) != nullptr);
    }
    for (auto op : {Operation::PowerOn, Operation::Arm, Operation::ClearFault, Operation::SelectSource})
        CHECK(operationRejection(op, 0, s) != nullptr);
    s.power = StatusSample<PowerStatusPayload>{{WirePowerState::Off,0,0,1},10};
    s.robot = StatusSample<RobotStatusPayload>{{WireRobotState::Disarmed,WireInputSource::CanRemote,0,0,0},10};
    s.powerFresh = s.robotFresh = true;
    // 全状態×操作元で受理条件を検査する。停止はpending/freshに依存しない。
    for (unsigned p = 0; p < 4; ++p) {
        for (unsigned r = 0; r < 4; ++r) {
            for (unsigned source = 0; source < 2; ++source) {
                s.power->value.state = static_cast<WirePowerState>(p);
                s.robot->value.state = static_cast<WireRobotState>(r);
                s.robot->value.source = static_cast<WireInputSource>(source);
                CHECK((operationRejection(Operation::PowerOn,0,s) == nullptr) ==
                      ((p == 0 || p == 3) && (r == 0 || r == 3)));
                CHECK((operationRejection(Operation::Arm,0,s) == nullptr) == (p == 2 && r == 0 && source == 1));
                CHECK((operationRejection(Operation::ClearFault,0,s) == nullptr) == (p == 2 && r == 3));
                CHECK((operationRejection(Operation::SelectSource,1,s) == nullptr) == (r == 0));
            }
        }
    }
    s.power->value.state = WirePowerState::On;
    s.robot->value.state = WireRobotState::Disarmed;
    s.robot->value.source = WireInputSource::CanRemote;
    CHECK(operationRejection(Operation::Arm,0,s) == nullptr);
    s.power->value.faultBits = 1;
    CHECK(operationRejection(Operation::Arm,0,s) != nullptr);
    s.power->value.faultBits = 0;
    s.robot->value.faultBits = 1;
    CHECK(operationRejection(Operation::Arm,0,s) != nullptr);
    s.robot->value.faultBits = 0;
    s.powerFresh = false;
    CHECK(operationRejection(Operation::Arm,0,s) != nullptr);
    s.powerFresh = true; s.robotFresh = false;
    CHECK(operationRejection(Operation::Arm,0,s) != nullptr);
    s.robotFresh = true;
    for (bool powerPending : {false,true}) {
        s.powerPending = powerPending;
        s.robotPending = !powerPending;
        CHECK(operationRejection(Operation::Arm,0,s) != nullptr);
        CHECK(operationRejection(Operation::Disarm,0,s) == nullptr);
        CHECK(operationRejection(Operation::PowerOff,0,s) == nullptr);
        CHECK(operationRejection(Operation::EmergencyStop,0,s) == nullptr);
    }
    // F303単体は別scope。通常運転の両基板鮮度条件を変更しない。
    PeerSnapshot bench{};
    constexpr auto scope=OperationScope::PowerBench;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    bench.power=StatusSample<PowerStatusPayload>{{WirePowerState::Off,0,0,1},10};
    bench.powerFresh=true;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)==nullptr);
    CHECK(operationRejection(Operation::PowerOn,0,bench)!=nullptr);
    for(auto op:{Operation::Arm,Operation::ClearFault,Operation::SelectSource})
        CHECK(operationRejection(op,0,bench,scope)!=nullptr);
    for(auto state:{WirePowerState::Precharge,WirePowerState::On}){
        bench.power->value.state=state;
        CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    }
    bench.power->value.state=WirePowerState::Fault;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)==nullptr);
    bench.powerPending=true;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    bench.powerPending=false;bench.powerFresh=false;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    bench.powerFresh=true;bench.robot=s.robot;bench.robotFresh=false;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    bench.robotFresh=true;
    CHECK(operationRejection(Operation::PowerOn,0,bench,scope)!=nullptr);
    CHECK(operationRejection(Operation::Disarm,0,bench,scope)==nullptr);
    CHECK(operationRejection(Operation::PowerOff,0,bench,scope)==nullptr);
    CHECK(operationRejection(Operation::EmergencyStop,0,bench,scope)==nullptr);
    CHECK(operationRejection(Operation::PowerOff,1,bench,scope)!=nullptr);
    // ROS番号とCAN Register IDは異なる。固定ID/DLC/BE番号を期待値で直接照合する。
    const std::uint32_t ids[]{0x0840C801,0x0440C802,0x0880C402,0x0480C403,0x0880C404,0x0880C405,0x0004FC01};
    for (unsigned i=1;i<=7;++i) {
        const auto op=static_cast<Operation>(i);
        const auto frame=operationFrame(op, i==6?1:0, 0x1234);
        CHECK(frame && frame->extended && frame->id == ids[i-1]);
        CHECK(frame->dlc == (i==7?0:i==6?3:2));
        if (i!=7) CHECK(frame->data[0]==0x12 && frame->data[1]==0x34);
        if (i==6) CHECK(frame->data[2]==1);
        CHECK(!operationFrame(op,2,0));
    }
    CHECK(!operationFrame(static_cast<Operation>(0),0,1));
    CHECK(!operationFrame(static_cast<Operation>(255),0,1));
    CHECK(operationRejection(static_cast<Operation>(255),0,s)!=nullptr);
    std::cout << "PASS operation preflight matrix, stop independence and existing CAN IDs\n";
}
