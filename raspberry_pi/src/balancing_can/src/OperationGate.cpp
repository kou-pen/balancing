#include "balancing/pi/OperationGate.hpp"

namespace balancing::pi {

bool isStopOperation(Operation op) noexcept {
    return op == Operation::PowerOff || op == Operation::Disarm ||
           op == Operation::EmergencyStop;
}

namespace {
bool validArguments(Operation op, std::uint8_t source) noexcept {
    // ROSからワイヤIDを直接渡さない。未知の列挙値と不要なsource指定を拒否する。
    switch (op) {
    case Operation::SelectSource: return source <= 1;
    case Operation::PowerOn: case Operation::PowerOff: case Operation::Arm:
    case Operation::Disarm: case Operation::ClearFault: case Operation::EmergencyStop:
        return source == 0;
    }
    return false;
}
}

const char* operationRejection(Operation op, std::uint8_t source,
                               const PeerSnapshot& s,OperationScope scope) noexcept {
    using namespace protocol;
    if (!validArguments(op, source)) return "invalid operation or source";
    // 単体電源試験の非停止操作はPOWER_ONのみ。F446の観測履歴があれば
    // 単体構成と矛盾するのでONを拒否する。観測不在は物理切離しの証明ではない。
    if (scope==OperationScope::PowerBench) {
        // 誤接続時にもDISARMを妨げない。停止は通常構成と同じ扱い。
        if (isStopOperation(op)) return nullptr;
        if (op!=Operation::PowerOn) return "power bench accepts power operations only";
        if (s.robot) return "robot observed; power bench requires isolated F303";
        if (!s.powerFresh || !s.power) return "fresh power status required";
        if (s.powerPending || s.robotPending) return "operation pending";
        if (s.power->value.state!=WirePowerState::Off && s.power->value.state!=WirePowerState::Fault)
            return "power must be off or fault";
        return nullptr;
    }
    // 停止には最新の電源・運転報告や空き応答枠を要求しない。
    if (isStopOperation(op)) return nullptr;
    if (!s.powerFresh || !s.robotFresh || !s.power || !s.robot)
        return "fresh power and robot status required";
    // 電源・運転操作を並行受付しない。受理待ちの電源状態だけでARMを許可しない。
    if (s.powerPending || s.robotPending) return "operation pending";
    const auto& power = s.power->value;
    const auto& robot = s.robot->value;
    switch (op) {
    case Operation::PowerOn:
        // FAULTラッチからの明示POWER_ONはF303が原因解消を最終判定する。
        if (robot.state != WireRobotState::Disarmed && robot.state != WireRobotState::Fault)
            return "robot must be disarmed or fault";
        if (power.state != WirePowerState::Off && power.state != WirePowerState::Fault)
            return "power must be off or fault";
        return nullptr;
    case Operation::Arm:
        if (power.state != WirePowerState::On || robot.state != WireRobotState::Disarmed ||
            robot.source != WireInputSource::CanRemote)
            return "ARM requires ON, DISARMED and CAN_REMOTE";
        // 未割当ビットから準備完了を推定しない。中立・機構安全は基板の最終判定。
        if (power.faultBits != 0 || robot.faultBits != 0) return "fault reported";
        return nullptr;
    case Operation::ClearFault:
        // ラッチされた故障ビットのゼロ化は解除の結果であり、Piで解除を捏造しない。
        if (power.state != WirePowerState::On || robot.state != WireRobotState::Fault)
            return "CLEAR_FAULT requires ON and robot FAULT";
        return nullptr;
    case Operation::SelectSource:
        if (robot.state != WireRobotState::Disarmed) return "source change requires DISARMED";
        return nullptr;
    default: return "invalid operation";
    }
}

std::optional<CanFrame> operationFrame(Operation op, std::uint8_t source,
                                      std::uint16_t requestId) noexcept {
    using namespace protocol;
    if (!validArguments(op, source)) return std::nullopt;
    // CANワイヤの優先度・DLC・バイト順を再実装せず既存Codecに委譲する。
    switch (op) {
    case Operation::PowerOn: return powerRequest(PowerRequestKind::On, requestId);
    case Operation::PowerOff: return powerRequest(PowerRequestKind::Off, requestId);
    case Operation::Arm: return encodeRemoteRequest({RemoteRequestKind::Arm, requestId});
    case Operation::Disarm: return encodeRemoteRequest({RemoteRequestKind::Disarm, requestId});
    case Operation::ClearFault: return encodeRemoteRequest({RemoteRequestKind::ClearFault, requestId});
    case Operation::SelectSource:
        return encodeRemoteRequest({RemoteRequestKind::SelectSource, requestId,
                                    static_cast<WireInputSource>(source)});
    case Operation::EmergencyStop: return emergencyStop();
    }
    return std::nullopt;
}

} // namespace balancing::pi
