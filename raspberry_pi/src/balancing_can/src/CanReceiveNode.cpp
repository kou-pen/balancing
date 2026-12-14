#include "balancing/pi/OperationGate.hpp"
#include "balancing/pi/MotionCandidate.hpp"
#include "balancing/communication/can/RemoteControlCodec.hpp"
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <cmath>

#include <balancing_interfaces/msg/power_status.hpp>
#include <balancing_interfaces/msg/robot_status.hpp>
#include <balancing_interfaces/msg/attitude_angle.hpp>
#include <balancing_interfaces/msg/attitude_rate.hpp>
#include <balancing_interfaces/msg/yaw_rate.hpp>
#include <balancing_interfaces/msg/chassis_state.hpp>
#include <balancing_interfaces/msg/wheel_state.hpp>
#include <balancing_interfaces/msg/leg_state.hpp>
#include <balancing_interfaces/msg/control_target.hpp>
#include <balancing_interfaces/msg/operation_result.hpp>
#include <balancing_interfaces/srv/operate.hpp>
#include <can_msgs/msg/frame.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <array>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

namespace balancing::pi {
namespace msg = balancing_interfaces::msg;
using Operate = balancing_interfaces::srv::Operate;
// ROS側列挙値と論理処理のずれはコンパイル時に拒否する。
static_assert(static_cast<unsigned>(Operation::PowerOn) == Operate::Request::POWER_ON);
static_assert(static_cast<unsigned>(Operation::PowerOff) == Operate::Request::POWER_OFF);
static_assert(static_cast<unsigned>(Operation::Arm) == Operate::Request::ARM);
static_assert(static_cast<unsigned>(Operation::Disarm) == Operate::Request::DISARM);
static_assert(static_cast<unsigned>(Operation::ClearFault) == Operate::Request::CLEAR_FAULT);
static_assert(static_cast<unsigned>(Operation::SelectSource) == Operate::Request::SELECT_SOURCE);
static_assert(static_cast<unsigned>(Operation::EmergencyStop) == Operate::Request::EMERGENCY_STOP);
using namespace std::chrono;

namespace {
// 型付き操作専用SocketCAN送信口。任意CANフレームをROSトピックから受け付けない。
// 非ブロッキングで一度だけ引き渡す。kernel受付はTX完了・物理停止ではない。
class OperationCanSocket final {
public:
    OperationCanSocket()=default;
    OperationCanSocket(const OperationCanSocket&)=delete;
    OperationCanSocket& operator=(const OperationCanSocket&)=delete;
    ~OperationCanSocket() { if (fd_>=0) ::close(fd_); }

    void open(const std::string& interface,bool fullOperations) {
        fullOperations_=fullOperations;
        const auto index=::if_nametoindex(interface.c_str());
        if (!index) throw std::runtime_error("operation CAN interface not found");
        fd_=::socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
        if (fd_<0) throw std::runtime_error("operation CAN socket failed");
        // 受信・応答照合は既存のkernel timestamp付き受信ノードが所有する。
        if (::setsockopt(fd_,SOL_CAN_RAW,CAN_RAW_FILTER,nullptr,0)<0)
            throw std::runtime_error("operation CAN receive filter failed");
        sockaddr_can addr{};
        addr.can_family=AF_CAN;
        addr.can_ifindex=static_cast<int>(index);
        if (::bind(fd_,reinterpret_cast<const sockaddr*>(&addr),sizeof(addr))<0)
            throw std::runtime_error("operation CAN bind failed");
    }
    bool enabled() const noexcept { return fd_>=0; }
    bool fullOperations() const noexcept { return enabled() && fullOperations_; }
    bool submitOperation(Operation op,std::uint8_t source,std::uint16_t id) const noexcept {
        if (!fullOperations() && !isStopOperation(op)) return false;
        const auto frame=operationFrame(op,source,id);
        return frame && submit(*frame);
    }
    bool submitMotion(const CanFrame& frame) const noexcept {
        // MotionCandidateが状態・時刻・数値上限を検査した結果だけを渡す。
        return fullOperations() && protocol::decodeMotionCommand(frame).has_value() && submit(frame);
    }
private:
    bool submit(const CanFrame& frame) const noexcept {
        if (!enabled() || !frame.extended || frame.dlc>8u) return false;
        can_frame raw{};
        raw.can_id=frame.id|CAN_EFF_FLAG;
        raw.len=frame.dlc;
        std::copy_n(frame.data.begin(),frame.dlc,raw.data);
        // EAGAIN/ENOBUFS/切断を含む失敗は返すだけ。再送ループは設けない。
        return ::send(fd_,&raw,sizeof(raw),MSG_DONTWAIT)==static_cast<ssize_t>(sizeof(raw));
    }
    int fd_{-1};
    bool fullOperations_{};
};
}


/** @brief 通常は受信専用。明示物理操作・停止専用・隔離試験を排他で選ぶROSノード。
 * @spec{BOARD-PI-001}
 * @spec{PROTO-REMOTE-001}
 * @spec{PROTO-PWR-001}
 * @warning 受信元は同一Pi上のros2_socketcan、use_bus_time=trueを前提とする。
 * 人工試験候補と物理送信は別経路。ROSの時刻は物理安全機構ではない。
 */
class CanReceiveNode final : public rclcpp::Node {
public:
    CanReceiveNode() : Node("balancing_can_receive") {
        if (get_parameter("use_sim_time").as_bool())
            throw std::invalid_argument("CAN kernel timestamps require system time");
        // 初期試験値。実機での通信期限は別途検証・確定する。
        // 稼働中の設定変更でPeerStateの期限とROSパラメータが乖離しないよう読取専用。
        statusAgeUs_ = readAge("status_max_age_ms", 500);
        observationAgeUs_ = readAge("observation_max_age_ms", 250);
        rcl_interfaces::msg::ParameterDescriptor testMode;
        testMode.read_only = true;
        testMode.description = "Artificial-frame test only; never connect to a CAN sender.";
        const bool enableTestOperations = declare_parameter<bool>("enable_operation_test", false, testMode);
        rcl_interfaces::msg::ParameterDescriptor stopMode;
        stopMode.read_only=true;
        stopMode.description="Explicit stop-only SocketCAN interface; empty disables physical transmission.";
        const auto stopInterface=declare_parameter<std::string>("stop_can_interface","",stopMode);
        stopMode.description="Bench emergency stop only; no other operation.";
        benchEstopOnly_=declare_parameter<bool>("bench_estop_only",false,stopMode);
        if(benchEstopOnly_ && stopInterface.empty())
            throw std::invalid_argument("bench ESTOP requires explicit stop CAN interface");
        stopMode.description="Explicit physical operation interface; empty disables non-stop physical transmission.";
        const auto operationInterface=declare_parameter<std::string>("operation_can_interface","",stopMode);
        const bool enableMotion=declare_parameter<bool>("enable_motion_test",false,testMode);
        stopMode.description="Measured and explicitly approved physical motion limits.";
        const bool physicalMotion=declare_parameter<bool>("physical_motion_verified",false,stopMode);
        stopMode.description="F303-only bench; requires physical isolation from drive hardware.";
        const bool powerBench=declare_parameter<bool>("power_bench_only",false,stopMode);
        if (powerBench && (operationInterface.empty() || physicalMotion))
            throw std::invalid_argument("power bench requires explicit operation interface without motion");
        scope_=powerBench?OperationScope::PowerBench:OperationScope::Robot;
        if (!stopInterface.empty() && !operationInterface.empty())
            throw std::invalid_argument("physical operation and stop-only modes are exclusive");
        if (physicalMotion && operationInterface.empty())
            throw std::invalid_argument("physical motion requires physical operation mode");
        if (!stopInterface.empty() || !operationInterface.empty()) {
            if (enableTestOperations || enableMotion)
                throw std::invalid_argument("physical operation modes are exclusive with artificial tests");
            operationSocket_.open(operationInterface.empty()?stopInterface:operationInterface,!operationInterface.empty());
        }
        const bool enableOperations=enableTestOperations || operationSocket_.enabled();
        responseAgeUs_ = enableOperations ? readAge("response_max_age_ms", 500) : 0;
        peer_ = PeerState({statusAgeUs_, responseAgeUs_});
        const auto start = clockPair();
        wallBoundaryNs_ = start.wallNs;
        lastClock_ = start;

        // 状態は周期更新して失効も通知する。履歴を再送するtransient_localは使用しない。
        const auto stateQos = rclcpp::QoS(1).reliable().durability_volatile();
        const auto observationQos = rclcpp::QoS(1).best_effort().durability_volatile();
        power_ = create_publisher<msg::PowerStatus>("power/status", stateQos);
        robot_ = create_publisher<msg::RobotStatus>("robot/status", stateQos);
        angle_ = create_publisher<msg::AttitudeAngle>("robot/attitude", observationQos);
        rate_ = create_publisher<msg::AttitudeRate>("robot/attitude_rate", observationQos);
        yaw_ = create_publisher<msg::YawRate>("robot/yaw_rate", observationQos);
        chassis_ = create_publisher<msg::ChassisState>("robot/chassis", observationQos);
        wheel_ = create_publisher<msg::WheelState>("robot/wheel_state", observationQos);
        left_ = create_publisher<msg::LegState>("robot/leg_left", observationQos);
        right_ = create_publisher<msg::LegState>("robot/leg_right", observationQos);
        target_ = create_publisher<msg::ControlTarget>("robot/control_target", observationQos);
        // 試験候補のトピックは人工試験だけ。実停止モードでは任意フレームの
        // publisherを作らず、同じ型付き操作サービスから送る。
        if (enableOperations) {
            if (enableTestOperations)
                candidate_ = create_publisher<can_msgs::msg::Frame>("operation_frame_candidate",
                    rclcpp::QoS(1).reliable().durability_volatile());
            result_ = create_publisher<msg::OperationResult>("robot/operation_result",
                rclcpp::QoS(16).reliable().durability_volatile());
            operate_ = create_service<Operate>("robot/operate",
                [this](const Operate::Request::SharedPtr req, Operate::Response::SharedPtr res) {
                    operate(*req, *res);
                });
        }
        // 速度入力は人工試験または認定済み物理用途に限定する。通常監視では購読しない。
        if (enableMotion || physicalMotion) {
            const auto age = physicalMotion ? readAge("physical_motion_max_age_ms",0) : readAge("motion_max_age_ms",100);
            rcl_interfaces::msg::ParameterDescriptor limits;
            limits.read_only = true;
            limits.description = "Artificial test bounds only; zero disables candidates.";
            if (physicalMotion) limits.description="Approved physical motion upper bounds; no default values.";
            const auto speed = declare_parameter<double>(physicalMotion?"physical_motion_max_speed_mps":"motion_test_max_speed_mps", 0.0, limits);
            const auto yaw = declare_parameter<double>(physicalMotion?"physical_motion_max_yaw_rad_s":"motion_test_max_yaw_rad_s", 0.0, limits);
            if (physicalMotion && (!std::isfinite(speed) || speed<=0 || speed>std::numeric_limits<float>::max() ||
                !std::isfinite(yaw) || yaw<=0 || yaw>std::numeric_limits<float>::max()))
                throw std::invalid_argument("physical motion requires explicit positive finite limits");
            motion_.emplace(MotionCandidateConfig{age, speed, yaw}, start.steadyUs);
            motionMaxAgeUs_ = age;
            if (enableMotion) motionOut_ = create_publisher<can_msgs::msg::Frame>("motion_frame_candidate", stateQos);
            motionIn_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                "cmd_vel", stateQos,
                [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr value) { motionInput(*value); });
        }
        // 受信バーストで異なるIDをすべてdepth=1に押し込めない。古いデータは時刻で拒否する。
        rx_ = create_subscription<can_msgs::msg::Frame>(
            "from_can_bus", rclcpp::QoS(64).best_effort().durability_volatile(),
            [this](can_msgs::msg::Frame::ConstSharedPtr frame) { receive(*frame); });
        timer_ = create_wall_timer(milliseconds(50), [this] {
            const auto clock = checkedClock();
            expireOperation(clock);
            updateMotionBoundary(clock);
            publishStatus(clock.steadyUs);
        });
    }

private:
    struct ClockPair {
        std::int64_t wallNs;
        std::uint64_t steadyUs;
    };

    /** @brief 同一ホストのCANカーネル時刻をローカル単調時刻へ換算するための採取。
     * @spec{BOARD-PI-001}
     */
    static ClockPair clockPair() {
        // 単調時計で壁時計を挟み、プリエンプションによる採取のずれを小さくする。
        for (unsigned i=0;;++i) {
            const auto before=duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
            const auto wall=duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
            const auto after=duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
            if (after-before<=1000 || i==2)
                return {wall,static_cast<std::uint64_t>(before+(after-before)/2)};
        }
    }

    std::uint64_t readAge(const char* name, std::int64_t defaultMs) {
        rcl_interfaces::msg::ParameterDescriptor desc;
        desc.read_only = true;
        desc.description = "Receive-only freshness limit in ms; test configuration, not a hardware safety limit.";
        const auto ms = declare_parameter<std::int64_t>(name, defaultMs, desc);
        if (ms < 1 || ms > 60000) throw std::invalid_argument(std::string(name) + " must be 1..60000 ms");
        return static_cast<std::uint64_t>(ms) * 1000;
    }

    /** @brief 試験候補の照合に必要な操作番号。PeerStateがCAN応答の照合を所有する。
     * @spec{BOARD-PI-001}
     */
    struct PendingOperation {
        Operation operation;
        std::uint16_t requestId;
        std::uint64_t submittedUs;
        std::string correlationId;
    };

    void finishOperation(std::uint8_t completion, std::uint8_t wireResult = 0) {
        if (!pending_) return;
        msg::OperationResult result;
        result.stamp = now();
        result.operation = static_cast<std::uint8_t>(pending_->operation);
        result.request_id = pending_->requestId;
        result.correlation_id = pending_->correlationId;
        result.completion = completion;
        result.wire_result = wireResult;
        // 結果は一度だけ。再発行・自動再送・実状態の変更を行わない。
        pending_.reset();
        result_->publish(result);
    }

    void expireOperation(const ClockPair& clock) {
        if (!pending_) return;
        if (clock.steadyUs < pending_->submittedUs) {
            invalidate(clock);
        } else if (clock.steadyUs - pending_->submittedUs >= responseAgeUs_) {
            // 期限後に旧状態で次の非停止操作を許可しない。新しい状態報告を要求する。
            finishOperation(msg::OperationResult::TIMEOUT);
            invalidate(clock);
        } else if (candidate_ && candidate_->get_subscription_count() == 0) {
            // 試験用consumer消失は引渡し後の不明扱い。物理CAN障害通知ではない。
            finishOperation(msg::OperationResult::TRANSPORT_ERROR);
            invalidate(clock);
        }
    }

    void invalidate(const ClockPair& clock) {
        // エラー・他基板ESTOP・壁時計の不連続で、キャッシュと境界以前のキューを失効。
        // 生値は残るがfresh=false。新たな報告なしで復帰させない。
        peer_.invalidate(clock.steadyUs);
        if (motion_) motion_->invalidate(clock.steadyUs);
        finishOperation(msg::OperationResult::CANCELLED);
        wallBoundaryNs_ = clock.wallNs;
        lastStampNs_.fill(0);
    }

    ClockPair checkedClock() {
        const auto clock = clockPair();
        // 壁時計はROS headerの比較だけに使い、期限は単調時計へ移す。
        // 大きな時刻補正（20 ms超）を検知したら旧データを失効する。
        // 小さな補正・未通知の欠落・送信元の真正性までは保証できない。
        const auto wallDelta = clock.wallNs - lastClock_.wallNs;
        const auto steadyDelta = (static_cast<std::int64_t>(clock.steadyUs) -
                                  static_cast<std::int64_t>(lastClock_.steadyUs))*1000;
        if (wallDelta < 0 || steadyDelta<0 || std::llabs(wallDelta - steadyDelta) > 20000000) {
            invalidate(clock);
            lastMotionStampNs_=0;
            // 人工試験専用。旧キューを消費するため鮮度期限1回分は速度候補を止める。
            motionResumeUs_=clock.steadyUs+motionMaxAgeUs_;
        }
        lastClock_ = clock;
        return clock;
    }

    /** @brief カーネル受信時刻から経過時間を求め、コールバック到着を新規受信と誤認しない。
     * @spec{BOARD-PI-001}
     */
    void receive(const can_msgs::msg::Frame& input) {
        const auto clock = checkedClock();
        expireOperation(clock);
        const auto& stamp = input.header.stamp;
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return;
        const auto stampNs = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
        if (stampNs <= wallBoundaryNs_ || stampNs > clock.wallNs) return;
        // usへの切上げで期限ぎりぎりの古いデータを若返らせない。
        const auto age = static_cast<std::uint64_t>(clock.wallNs - stampNs + 999) / 1000;
        if (age >= statusAgeUs_ && age >= observationAgeUs_ && age >= responseAgeUs_) return;
        if (age > clock.steadyUs) return;
        const auto receivedUs = clock.steadyUs - age;
        if (input.is_error) {
            // 他のエラービットを伴わないCAN_ERR_CRTL_ACTIVE（正常状態への復帰通知）は無視する。
            if ((input.id & 0x1FFFFFFFu) == 0x04u && input.data[0] == 0 &&
                input.data[1] == 0x40u && input.data[2] == 0) {
                return;
            }
            if (age < std::max(statusAgeUs_,responseAgeUs_)) {
                invalidate(clock);
                publishStatus(clock.steadyUs);
            }
            return;
        }

        const CanFrame frame{input.id, input.data, input.dlc, input.is_extended};
        const auto decoded = decodeIncoming(frame, input.is_rtr, false);
        if (!decoded) return;
        const auto index = decoded->index();
        if (stampNs <= lastStampNs_[index]) return;

        if (std::holds_alternative<protocol::NodeId>(*decoded)) {
            if (age < std::max(statusAgeUs_,responseAgeUs_)) {
                invalidate(clock);
                publishStatus(clock.steadyUs);
            }
            return;
        }
        if (std::holds_alternative<protocol::PowerStatusPayload>(*decoded) ||
            std::holds_alternative<protocol::RobotStatusPayload>(*decoded)) {
            // タイマー間の短い期限切れも、新しい状態で上書きする前に検出する。
            updateMotionBoundary(clock);
            if (peer_.acceptStatus(*decoded, receivedUs, clock.steadyUs)) {
                lastStampNs_[index] = stampNs;
                updateMotionBoundary(clock);
                publishStatus(clock.steadyUs);
            }
            return;
        }
        // 受理結果は実状態とは別。試験モードで照合中の要求だけを終端通知する。
        if (pending_ && (std::holds_alternative<protocol::PowerResult>(*decoded) ||
                         std::holds_alternative<protocol::RemoteResult>(*decoded))) {
            if (const auto matched = peer_.acceptResponse(*decoded, receivedUs, clock.steadyUs)) {
                const auto wire = std::visit([](const auto& v) {
                    return static_cast<std::uint8_t>(v.result);
                }, *matched);
                finishOperation(msg::OperationResult::MATCHED, wire);
                // 応答のバス時刻を境界にする。後続の状態が同じROSキューにあっても捨てない。
                peer_.invalidateAt(receivedUs,clock.steadyUs);
                if (motion_) motion_->invalidate(clock.steadyUs);
                wallBoundaryNs_=std::max<std::int64_t>(wallBoundaryNs_,stampNs);
                publishStatus(clock.steadyUs);
            }
            return;
        }
        // FAULT履歴の再構成は後工程。
        if (age >= observationAgeUs_) return;
        if (publishObservation(*decoded, receivedUs, clock.steadyUs)) lastStampNs_[index] = stampNs;
    }

    /** @brief 型付き操作受付。実機への送信完了や操作成立は返さない。
     * @spec{BOARD-PI-001}
     */
    void operate(const Operate::Request& req, Operate::Response& res) {
        const auto clock = checkedClock();
        expireOperation(clock);
        const auto op = static_cast<Operation>(req.operation);
        res.submission = Operate::Response::REJECTED;
        if (req.correlation_id.size() > 32 ||
            !std::all_of(req.correlation_id.begin(), req.correlation_id.end(),
                         [](unsigned char c) { return c >= 0x20u && c <= 0x7eu; })) {
            res.detail="invalid ROS correlation id";
            return;
        }
        // Benchからは既存broadcast ESTOPだけ。ROS直接呼出しでも通常停止やARMを拒否。
        if (benchEstopOnly_ && op!=Operation::EmergencyStop) {
            res.detail="bench emergency stop only";
            return;
        }
        if (const auto reason = operationRejection(op, req.source, peer_.snapshot(clock.steadyUs),scope_)) {
            res.detail = reason;
            return;
        }
        const bool stop = isStopOperation(op);
        if (operationSocket_.enabled() && !operationSocket_.fullOperations() && !stop) {
            res.detail="physical stop-only mode";
            return;
        }
        // 同時に一つの非停止要求だけを許可する。停止は旧要求の照合を取消す。
        if (operationSocket_.fullOperations() && op==Operation::Arm && !motion_) {
            res.detail="physical ARM requires approved motion input";
            return;
        }
        if (!stop && pending_) {
            res.detail = "operation pending";
            return;
        }
        // 停止はDDSの発見状態に依存させない。ただし候補の送達は保証しない。
        if (!stop && !operationSocket_.fullOperations() && (!candidate_ || candidate_->get_subscription_count() == 0)) {
            res.detail = "no test candidate consumer";
            return;
        }
        const bool numbered = op != Operation::EmergencyStop;
        // 1..65535を周回し、0は非追跡ESTOP用にスキップする。
        std::uint16_t id = 0;
        if (numbered) {
            id = nextId_;
            nextId_ = (nextId_ == std::numeric_limits<std::uint16_t>::max())
                         ? std::uint16_t{1}
                         : static_cast<std::uint16_t>(nextId_ + 1);
        }
        const auto frame = operationFrame(op, req.source, id);
        if (!frame) {
            res.detail = "codec rejected operation";
            return;
        }
        if (stop) invalidate(clock);
        if (motion_) motion_->invalidate(clock.steadyUs);
        can_msgs::msg::Frame candidate;
        candidate.header.stamp = now();
        candidate.id = frame->id;
        candidate.is_extended = frame->extended;
        candidate.dlc = frame->dlc;
        candidate.data = frame->data;
        // publish()の成功はテストトピックへの引渡しだけ。実CANのTX完了ではない。
        // 実送信はROSフレームトピックを通さない。高速応答を失わないよう
        // 送信直前を照合境界とし、kernel受付後にのみ要求を登録する。
        const auto beforeSend=operationSocket_.enabled()?checkedClock():clockPair();
        // 非停止の物理操作は送信前に最新鮮度と照合枠を再検査する。
        // 送信済みなのに照合不能となる要求を先に排除し、送信失敗時は登録しない。
        std::optional<PeerState> prepared{};
        if (operationSocket_.fullOperations() && !stop) {
            if (const auto reason=operationRejection(op,req.source,peer_.snapshot(beforeSend.steadyUs),scope_)) {
                res.detail=reason;
                return;
            }
            prepared=peer_;
            if (!numbered || !prepared->trackSubmitted(*frame,beforeSend.steadyUs)) {
                res.detail="operation response tracking unavailable";
                return;
            }
        }
        try {
            if (operationSocket_.enabled()) {
                if (!operationSocket_.submitOperation(op,req.source,id)) {
                    invalidate(checkedClock());
                    res.detail="operation CAN kernel submission failed";
                    publishStatus(clockPair().steadyUs);
                    return;
                }
            } else {
                candidate_->publish(candidate);
            }
        } catch (const std::exception& e) {
            invalidate(checkedClock());
            res.detail = e.what();
            return;
        }
        // 試験候補は引渡し後、物理送信はsend直前の時刻を照合境界にする。
        // 壁時計補正は次のcheckedClockで失効させる。
        // 枯渇後の停止は照合登録しない。再利用番号で古い応答を拾わないため。
        const auto submitted = operationSocket_.enabled() ? beforeSend : clockPair();
        const bool tracked = prepared.has_value() ||
            (numbered && peer_.trackSubmitted(*frame, submitted.steadyUs));
        if (prepared) peer_=*prepared;
        if (tracked) {
            pending_ = PendingOperation{op, id, submitted.steadyUs, req.correlation_id};
            res.submission = Operate::Response::SUBMITTED;
            res.request_id = id;
            res.detail = operationSocket_.enabled() ? "operation CAN kernel submitted; not TX completion" : "test candidate submitted";
        } else if (stop) {
            res.submission = Operate::Response::SUBMITTED_UNTRACKED;
            res.detail = operationSocket_.enabled() ? "operation CAN kernel submitted without response tracking" : "test candidate submitted without response tracking";
        } else {
            // 通常は事前検査・単一executor・未使用番号で到達しない。
            // 既に引渡した候補をREJECTEDと偽らず、照合不能の終端を一回通知する。
            pending_ = PendingOperation{op, id, submitted.steadyUs, req.correlation_id};
            res.submission = Operate::Response::SUBMITTED;
            res.request_id = id;
            res.detail = operationSocket_.enabled() ? "operation CAN kernel submitted; response tracking failed" : "test candidate submitted; response tracking failed";
            finishOperation(msg::OperationResult::TRANSPORT_ERROR);
            invalidate(submitted);
        }
        publishStatus(submitted.steadyUs);
    }

    // 状態/操作元・鮮度の切替を境界として記録し、切替前に作られた指令を捨てる。
    // 周期状態報告の連番だけが変化しても、正常な新規入力は妨げない。
    void updateMotionBoundary(const ClockPair& clock) {
        if (!motion_) return;
        const auto s = peer_.snapshot(clock.steadyUs);
        const bool ready = s.powerFresh && s.robotFresh && s.power && s.robot &&
            !s.powerPending && !s.robotPending &&
            s.power->value.state == protocol::WirePowerState::On &&
            s.power->value.faultBits == 0 && s.robot->value.faultBits == 0 &&
            s.robot->value.source == protocol::WireInputSource::CanRemote &&
            s.robot->value.state != protocol::WireRobotState::Fault &&
            (operationSocket_.fullOperations() || (motionOut_ && motionOut_->get_subscription_count() != 0));
        const auto state = ready ? std::optional<protocol::WireRobotState>{s.robot->value.state}
                                 : std::nullopt;
        if (!state || state != motionState_) motion_->invalidate(clock.steadyUs);
        motionState_ = state;
    }

    void motionInput(const geometry_msgs::msg::TwistStamped& value) {
        const auto clock = checkedClock();
        expireOperation(clock);
        updateMotionBoundary(clock);
        const auto& stamp = value.header.stamp;
        if (clock.steadyUs<motionResumeUs_ || !motionState_ || stamp.sec < 0 || stamp.nanosec >= 1000000000U) return;
        const auto stampNs = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
        if (stampNs <= wallBoundaryNs_ || stampNs <= lastMotionStampNs_ || stampNs > clock.wallNs) return;
        // 換算時の丸め・時計採取誤差で同じROS stampを再受理しない。
        lastMotionStampNs_ = stampNs;
        // 元の生成時刻から経過usを切り上げる。コールバック到着で鮮度を更新しない。
        const auto age = static_cast<std::uint64_t>(clock.wallNs - stampNs + 999) / 1000;
        if (age >= motionMaxAgeUs_ || age > clock.steadyUs) return;
        const auto& linear = value.twist.linear;
        const auto& angular = value.twist.angular;
        if ((!value.header.frame_id.empty() && value.header.frame_id != "base_link") ||
            !std::isfinite(linear.x) || !std::isfinite(angular.z) ||
            !(std::abs(linear.y) <= 1e-6) || !(std::abs(linear.z) <= 1e-6) ||
            !(std::abs(angular.x) <= 1e-6) || !(std::abs(angular.y) <= 1e-6)) return;
        const auto frame = motion_->accept({clock.steadyUs - age, linear.x, angular.z},
                                           peer_.snapshot(clock.steadyUs), clock.steadyUs);
        if (!frame) return;
        // 物理用途では生成直後に一回だけ引き渡す。旧指令を周期再送しない。
        if (operationSocket_.fullOperations()) {
            if (!operationSocket_.submitMotion(*frame)) {
                invalidate(checkedClock());
                publishStatus(clockPair().steadyUs);
                RCLCPP_ERROR(get_logger(),"motion CAN kernel submission failed");
            }
            return;
        }
        // 人工候補のstampは入力生成時刻のまま。
        can_msgs::msg::Frame candidate;
        candidate.header.stamp = stamp;
        candidate.id = frame->id;
        candidate.is_extended = frame->extended;
        candidate.dlc = frame->dlc;
        candidate.data = frame->data;
        try { motionOut_->publish(candidate); }
        catch (const std::exception& e) {
            invalidate(checkedClock());
            publishStatus(clockPair().steadyUs);
            RCLCPP_ERROR(get_logger(),"motion candidate publish failed: %s",e.what());
        }
    }

    void publishStatus(std::uint64_t nowUs) {
        const auto snapshot = peer_.snapshot(nowUs);
        const auto stamp = now();
        msg::PowerStatus power;
        power.stamp = stamp;
        power.has_sample = snapshot.power.has_value();
        power.fresh = snapshot.powerFresh;
        power.request_pending = snapshot.powerPending;
        if (snapshot.power) {
            const auto& sample = *snapshot.power;
            power.sample_age_us = nowUs>=sample.receivedAtUs ? nowUs-sample.receivedAtUs : std::numeric_limits<std::uint64_t>::max();
            power.state = static_cast<std::uint8_t>(sample.value.state);
            power.flags = sample.value.flags;
            power.fault_bits = sample.value.faultBits;
            power.sequence = sample.value.sequence;
        }
        power_->publish(power);
        msg::RobotStatus robot;
        robot.stamp = stamp;
        robot.has_sample = snapshot.robot.has_value();
        robot.fresh = snapshot.robotFresh;
        robot.request_pending = snapshot.robotPending;
        if (snapshot.robot) {
            const auto& sample = *snapshot.robot;
            robot.sample_age_us = nowUs>=sample.receivedAtUs ? nowUs-sample.receivedAtUs : std::numeric_limits<std::uint64_t>::max();
            robot.state = static_cast<std::uint8_t>(sample.value.state);
            robot.source = static_cast<std::uint8_t>(sample.value.source);
            robot.flags = sample.value.flags;
            robot.fault_bits = sample.value.faultBits;
            robot.validity = sample.value.validity;
        }
        robot_->publish(robot);
    }

    template<class Message>
    void publishSample(const typename rclcpp::Publisher<Message>::SharedPtr& publisher,
                       Message value, std::uint64_t receivedUs, std::uint64_t nowUs) {
        // stampは発行時刻。受信元時刻の絶対値ではなく経過usを渡す。
        value.stamp = now();
        if (nowUs<receivedUs) return;
        value.sample_age_us = nowUs - receivedUs;
        if (value.sample_age_us < observationAgeUs_) publisher->publish(value);
    }

    bool publishObservation(const Incoming& incoming, std::uint64_t receivedUs, std::uint64_t nowUs) {
        // 各CAN観測は独立。姿勢・速度等を同じ計測時刻として合成しない。
        return std::visit([this, receivedUs, nowUs](const auto& v) {
            using T = std::decay_t<decltype(v)>;
            if constexpr (std::is_same_v<T, protocol::AttitudeAngle>) {
                msg::AttitudeAngle m; m.pitch_rad = v.pitchRad; m.roll_rad = v.rollRad;
                publishSample(angle_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::AttitudeRate>) {
                msg::AttitudeRate m; m.pitch_rad_s = v.pitchRadS; m.roll_rad_s = v.rollRadS;
                publishSample(rate_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::YawRate>) {
                msg::YawRate m; m.yaw_rad_s = v.yawRadS; publishSample(yaw_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::ChassisState>) {
                msg::ChassisState m; m.position_m = v.positionM; m.velocity_mps = v.velocityMps;
                publishSample(chassis_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::WheelState>) {
                msg::WheelState m; m.left_rad_s = v.leftRadS; m.right_rad_s = v.rightRadS;
                publishSample(wheel_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::LeftLegState>) {
                msg::LegState m; m.length_m = v.lengthM; m.angle_rad = v.angleRad;
                publishSample(left_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::RightLegState>) {
                msg::LegState m; m.length_m = v.lengthM; m.angle_rad = v.angleRad;
                publishSample(right_, m, receivedUs, nowUs);
            } else if constexpr (std::is_same_v<T, protocol::ControlTarget>) {
                msg::ControlTarget m; m.velocity_mps = v.velocityMps; m.yaw_rate_rad_s = v.yawRateRadS;
                publishSample(target_, m, receivedUs, nowUs);
            } else {
                return false;
            }
            return true;
        }, incoming);
    }

    std::optional<MotionCandidate> motion_;
    std::optional<protocol::WireRobotState> motionState_;
    std::uint64_t motionMaxAgeUs_{}, motionResumeUs_{};
    std::int64_t lastMotionStampNs_{};
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr motionOut_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr motionIn_;
    OperationCanSocket operationSocket_;
    PeerState peer_;
    OperationScope scope_{OperationScope::Robot};
    bool benchEstopOnly_{};
    std::uint64_t statusAgeUs_{};
    std::uint64_t observationAgeUs_{};
    std::uint64_t responseAgeUs_{};
    std::uint16_t nextId_{1};
    std::optional<PendingOperation> pending_{};
    rclcpp::Publisher<can_msgs::msg::Frame>::SharedPtr candidate_;
    rclcpp::Publisher<msg::OperationResult>::SharedPtr result_;
    rclcpp::Service<Operate>::SharedPtr operate_;
    ClockPair lastClock_{};
    std::int64_t wallBoundaryNs_{};
    std::array<std::int64_t, std::variant_size_v<Incoming>> lastStampNs_{};
    rclcpp::Publisher<msg::PowerStatus>::SharedPtr power_;
    rclcpp::Publisher<msg::RobotStatus>::SharedPtr robot_;
    rclcpp::Publisher<msg::AttitudeAngle>::SharedPtr angle_;
    rclcpp::Publisher<msg::AttitudeRate>::SharedPtr rate_;
    rclcpp::Publisher<msg::YawRate>::SharedPtr yaw_;
    rclcpp::Publisher<msg::ChassisState>::SharedPtr chassis_;
    rclcpp::Publisher<msg::WheelState>::SharedPtr wheel_;
    rclcpp::Publisher<msg::LegState>::SharedPtr left_, right_;
    rclcpp::Publisher<msg::ControlTarget>::SharedPtr target_;
    rclcpp::Subscription<can_msgs::msg::Frame>::SharedPtr rx_;
    rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace balancing::pi

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        // PeerStateは単一所有者。購読とタイマーを単一スレッドで処理する。
        rclcpp::spin(std::make_shared<balancing::pi::CanReceiveNode>());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("balancing_can_receive"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
