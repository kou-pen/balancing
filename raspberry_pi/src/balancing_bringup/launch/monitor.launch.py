"""BOARD-PI-001: 状態監視と記録だけの部分起動。rmw_zenoh_cppのpeer間通信を使う。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import Shutdown, matches_action
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution, NotEqualsSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    shutdown_requested = False

    def shutdown_once(context, reason):
        # 複数ノードの終了通知を一つにまとめる。ROS lifecycle adapterも一度だけ終了する。
        nonlocal shutdown_requested
        if context.is_shutdown or shutdown_requested:
            return []
        shutdown_requested = True
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]

    def stop_all(reason):
        return OpaqueFunction(function=shutdown_once, args=[reason])
    # インターフェース指定時だけ受信ノードを追加する。senderは生成しない。
    # bus timeはカーネル受信時刻であり、滞留フレームを新規報告と誤認しないために必要。
    receiver = LifecycleNode(
        package="ros2_socketcan", executable="socket_can_receiver_node_exe",
        name="socket_can_receiver", namespace=namespace,
        condition=IfCondition(NotEqualsSubstitution(LaunchConfiguration("can_interface"), "")),
        parameters=[{
            "interface": ParameterValue(LaunchConfiguration("can_interface"), value_type=str),
            "enable_can_fd": False,
            "use_bus_time": True,
            "warn_on_receive_timeout": False,
        }],
        output="screen",
        on_exit=[stop_all("SocketCAN receiver exited")])
    # lifecycleのconfigure成功を確認してからactivateする。失敗時は起動を再試行しない。
    configure = RegisterEventHandler(OnProcessStart(
        target_action=receiver,
        on_start=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(receiver),
            transition_id=Transition.TRANSITION_CONFIGURE))]))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=receiver, start_state="configuring", goal_state="inactive",
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(receiver),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    # 受信開始に失敗した場合に監視だけが起動済みに見えないよう、Launch全体を終了する。
    configure_failed = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=receiver, start_state="configuring", goal_state="unconfigured",
        entities=[stop_all("SocketCAN configure failed")]))
    activate_failed = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=receiver, start_state="activating", goal_state="inactive",
        entities=[stop_all("SocketCAN activate failed")]))
    # 管理対象ノードの終了時には残りも停止し、Web側が記録を確定する。
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="",
                              description="Existing CAN interface for reception only; empty disables SocketCAN"),
        DeclareLaunchArgument("namespace", default_value="",
                              description="ROS namespace for monitor and receiver"),
        DeclareLaunchArgument("web_host", default_value="0.0.0.0",
                              description="IPv4 listen address; trusted LAN or 127.0.0.1"),
        DeclareLaunchArgument("web_port", default_value="8080",
                              description="HTTP port"),
        DeclareLaunchArgument("bag_dir",
                              default_value=PathJoinSubstitution([EnvironmentVariable("HOME"), "balancing-bags"]),
                              description="Recording root on the host"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"),
        SetEnvironmentVariable("ZENOH_ROUTER_CHECK_ATTEMPTS", "-1"),
        SetEnvironmentVariable("ZENOH_CONFIG_OVERRIDE",
                               'mode="peer";connect/endpoints=[];listen/endpoints=["tcp/127.0.0.1:0"];'
                               'scouting/multicast/enabled=true;scouting/multicast/interface="127.0.0.1"'),
        configure, activate, configure_failed, activate_failed, receiver,
        Node(package="balancing_can", executable="balancing_can_receive",
             namespace=namespace, parameters=[{"enable_operation_test": False}],
             output="screen", on_exit=[stop_all("CAN receiver exited")]),
        Node(package="balancing_web", executable="monitor", namespace=namespace,
             arguments=["--host", LaunchConfiguration("web_host"),
                        "--port", LaunchConfiguration("web_port"),
                        "--bag-dir", LaunchConfiguration("bag_dir")],
             output="screen", sigterm_timeout="12", sigkill_timeout="3",
             on_exit=[stop_all("Web monitor exited")]),
    ])
