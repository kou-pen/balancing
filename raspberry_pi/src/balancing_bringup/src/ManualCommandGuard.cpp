#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace balancing::pi {

/** @brief 手動mux出力から期限内の新しい平面速度指令だけを渡す。
 * @spec{BOARD-PI-001}
 * @warning ROS入力の検査のみ。実CAN送信、ARM許可、駆動上限を実装しない。
 * 同一ホストの実時間でstampを生成する前提。異なる時計の入力は対象外。
 */
class ManualCommandGuard final : public rclcpp::Node {
public:
    ManualCommandGuard() : Node("manual_command_guard") {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        descriptor.description = "ROS input age limit for bench testing; not a hardware safety limit.";
        const auto ms = declare_parameter<std::int64_t>("max_age_ms", 100, descriptor);
        if (ms < 1 || ms > 1000) throw std::invalid_argument("max_age_ms must be 1..1000");
        maxAgeNs_ = ms * 1000000;
        if (get_parameter("use_sim_time").as_bool())
            throw std::invalid_argument("manual command guard requires system time");
        lastClock_ = clockPair();
        boundaryNs_ = lastClock_.wallNs;
        // 履歴再送を避ける。期限はmuxの受信時刻ではなく、生成元stampから評価する。
        const auto qos = rclcpp::QoS(1).reliable().durability_volatile();
        output_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", qos);
        input_ = create_subscription<geometry_msgs::msg::TwistStamped>(
            "cmd_vel_mux", qos,
            [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr value) { accept(*value); });
        // 無通信中の大きな時計補正も検出する。タイマーから指令は発行しない。
        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { checkedClock(); });
    }

private:
    struct ClockPair {
        std::int64_t wallNs;
        std::int64_t steadyNs;
    };

    static ClockPair clockPair() {
        using namespace std::chrono;
        for (unsigned i=0;;++i) {
            const auto before=duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
            const auto wall=duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
            const auto after=duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
            if (after-before<=1000000 || i==2) return {wall,before+(after-before)/2};
        }
    }

    ClockPair checkedClock() {
        const auto current = clockPair();
        const auto wallElapsed = current.wallNs - lastClock_.wallNs;
        const auto steadyElapsed = current.steadyNs - lastClock_.steadyNs;
        // 時計補正後は旧キューを復帰させない。20msは試験用の不連続判定値。
        if (wallElapsed < 0 || steadyElapsed < 0 ||
            std::llabs(wallElapsed - steadyElapsed) > 20000000) {
            boundaryNs_ = current.wallNs;
            // 新しい時計区間を開始し、鮮度期限1回分は候補を破棄する。
            // 人工試験用。同じstampを持つ別時計区間の完全な識別はできない。
            lastAcceptedNs_=0;
            resumeNs_=current.steadyNs+maxAgeNs_;
        }
        lastClock_ = current;
        return current;
    }

    void accept(const geometry_msgs::msg::TwistStamped& value) {
        const auto current = checkedClock();
        const auto& stamp = value.header.stamp;
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) return;
        const auto stampNs = static_cast<std::int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
        // 起動以前・未来・期限到達・重複/逆順の指令を新規入力とみなさない。
        if (current.steadyNs<resumeNs_ || stampNs <= boundaryNs_ || stampNs <= lastAcceptedNs_ ||
            stampNs > current.wallNs || current.wallNs - stampNs >= maxAgeNs_) return;
        const auto& linear = value.twist.linear;
        const auto& angular = value.twist.angular;
        // 座標変換は行わない。前後速度とYaw角速度だけを扱い、他軸を黙って捨てない。
        if (value.header.frame_id != "base_link" ||
            !std::isfinite(linear.x) || !std::isfinite(angular.z) ||
            linear.y != 0.0 || linear.z != 0.0 || angular.x != 0.0 || angular.y != 0.0) return;
        // CAN側でも独立した鮮度・状態・上限検査が必要。古い指令の周期再送はしない。
        lastAcceptedNs_ = stampNs;
        output_->publish(value);
    }

    std::int64_t maxAgeNs_{};
    std::int64_t boundaryNs_{};
    std::int64_t lastAcceptedNs_{},resumeNs_{};
    ClockPair lastClock_{};
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr output_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr input_;
    rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace balancing::pi

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<balancing::pi::ManualCommandGuard>());
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("manual_command_guard"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
