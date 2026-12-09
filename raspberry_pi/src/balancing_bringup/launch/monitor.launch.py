"""BOARD-PI-001: 通常は受信監視。隔離試験だけ送信を含む一括起動。"""
import json
import os
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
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
    test_mode = LaunchConfiguration("isolated_operation_test")
    # 同じ起動引数をCANとWebへ渡し、表示と照合の期限を揃える。
    age_names = ("status_max_age_ms", "observation_max_age_ms", "response_max_age_ms")
    age_params = {name: ParameterValue(LaunchConfiguration(name), value_type=int) for name in age_names}
    age_args = [arg for name in age_names for arg in
                ("--" + name.replace("_", "-"), LaunchConfiguration(name))]

    def check_test_environment(context):
        # 送信を伴う起動は非特権の隔離vcanだけ。物理CANへ設定を流用しない。
        if not IfCondition(test_mode).evaluate(context):
            return []
        links = json.loads(subprocess.check_output(["ip", "-j", "-details", "link", "show"], text=True))
        if (os.geteuid() == 0 or len(links) != 2 or
                {link.get("ifname") for link in links} != {"lo", "vcanbaltest"} or
                any("UP" not in link.get("flags", []) for link in links) or
                next(link for link in links if link["ifname"] == "vcanbaltest").get("linkinfo", {}).get("info_kind") != "vcan" or
                LaunchConfiguration("can_interface").perform(context) != "vcanbaltest" or
                LaunchConfiguration("web_host").perform(context) != "127.0.0.1"):
            raise RuntimeError("operation test requires unprivileged isolated vcanbaltest and loopback HTTP")
        return []

    def shutdown_once(context, reason):
        # 複数ノードの終了通知を一つにまとめる。ROS lifecycle adapterも一度だけ終了する。
        nonlocal shutdown_requested
        if context.is_shutdown or shutdown_requested:
            return []
        shutdown_requested = True
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]

    def stop_all(reason):
        return OpaqueFunction(function=shutdown_once, args=[reason])
    # インターフェース指定時だけ受信ノードを追加する。通常は送信ノードなし。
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
            # v1の他基板からの状態・応答・停止通知。標準IDのC620をkernelで除外。
            # EFF/RTRを含む完全一致、別にCAN error maskを指定。
            "filters": "00047c01:DFFFFFFF,0004bc01:DFFFFFFF,0840bc03:DFFFFFFF,08408c04:DFFFFFFF,08804c06:DFFFFFFF,0cc04c01:DFFFFFFF,0cc04c02:DFFFFFFF,0cc04c03:DFFFFFFF,0cc04c04:DFFFFFFF,0cc04c05:DFFFFFFF,0cc04c06:DFFFFFFF,0cc04c07:DFFFFFFF,0cc04c08:DFFFFFFF,0cc04c09:DFFFFFFF,0cc04c0a:DFFFFFFF,04c04c20:DFFFFFFF,04c04c21:DFFFFFFF,04c04c22:DFFFFFFF,0cc04c82:DFFFFFFF,0d004c02:DFFFFFFF,0d004c03:DFFFFFFF,#1FFFFFFF",
        }],
        output="screen",
        on_exit=[stop_all("SocketCAN receiver exited")])
    # 試験時だけ操作・速度の各候補を既存SocketCAN senderに結合する。
    # 物理CANや通常監視では起動条件が成立しない。
    senders = [
        LifecycleNode(package="ros2_socketcan", executable="socket_can_sender_node_exe",
                      name=f"socket_can_{kind}_sender", namespace=namespace,
                      condition=IfCondition(test_mode),
                      parameters=[{"interface": "vcanbaltest", "enable_can_fd": False,
                                   "enable_frame_loopback": True}],
                      remappings=[("to_can_bus", f"{kind}_frame_candidate")],
                      output="screen", on_exit=[stop_all(f"SocketCAN {kind} sender exited")])
        for kind in ("motion", "operation")
    ]
    test_web = Node(package="balancing_web", executable="monitor", namespace=namespace,
                    arguments=["--host", "127.0.0.1", "--port", LaunchConfiguration("web_port"),
                               "--bag-dir", LaunchConfiguration("bag_dir"), *age_args, "--enable-operation-test",
                               "--enable-input-test", "--enable-input-ros-test"],
                    output="screen", sigterm_timeout="12", sigkill_timeout="3",
                    on_exit=[stop_all("Web test monitor exited")])
    active = set()

    def transport_active(context, label):
        # HTTP操作を公開するのは全3端点のactive成立後。一部だけ開始した状態で
        # 操作受付を開始しない。終了要求後の遅延通知でもWebを起動しない。
        if context.is_shutdown or shutdown_requested or label in active:
            return []
        active.add(label)
        if IfCondition(test_mode).evaluate(context) and active == {"receiver", "motion", "operation"}:
            return [test_web]
        return []

    def lifecycle_handlers(node, label):
        return [
            RegisterEventHandler(OnProcessStart(
                target_action=node, on_start=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE))])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="configuring", goal_state="inactive",
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE))])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="activating", goal_state="active",
                entities=[OpaqueFunction(function=transport_active, args=[label])])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="configuring", goal_state="unconfigured",
                entities=[stop_all(f"SocketCAN {label} configure failed")])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="activating", goal_state="inactive",
                entities=[stop_all(f"SocketCAN {label} activate failed")])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, goal_state="shuttingdown",
                entities=[stop_all(f"SocketCAN {label} shutting down")])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, goal_state="errorprocessing",
                entities=[stop_all(f"SocketCAN {label} lifecycle error")])),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state="active", goal_state="deactivating",
                entities=[stop_all(f"SocketCAN {label} deactivated")])),
        ]

    transport = [receiver, *senders]
    handlers = [handler for node, label in zip(transport, ("receiver", "motion", "operation"))
                for handler in lifecycle_handlers(node, label)]
    # 管理対象ノードの終了時には残りも停止し、Web側が記録を確定する。
    return LaunchDescription([
        DeclareLaunchArgument("isolated_operation_test", default_value="false", choices=["false", "true"],
                              description="Artificial full-path test in isolated vcan namespace only"),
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
        *[DeclareLaunchArgument(name, default_value=value) for name, value in
          zip(age_names, ("500", "250", "500"))],
        UnsetEnvironmentVariable("ZENOH_SESSION_CONFIG_URI"),
        UnsetEnvironmentVariable("ZENOH_ROUTER_CONFIG_URI"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"),
        SetEnvironmentVariable("ZENOH_ROUTER_CHECK_ATTEMPTS", "-1"),
        SetEnvironmentVariable("ZENOH_CONFIG_OVERRIDE",
                               'mode="peer";connect/endpoints=[];listen/endpoints=["tcp/127.0.0.1:0"];'
                               'scouting/multicast/enabled=true;scouting/multicast/interface="127.0.0.1"'),
        OpaqueFunction(function=check_test_environment),
        *handlers, *transport,
        Node(package="balancing_can", executable="balancing_can_receive",
             namespace=namespace, parameters=[{
                 **age_params,
                 "enable_operation_test": ParameterValue(test_mode, value_type=bool),
                 "enable_motion_test": ParameterValue(test_mode, value_type=bool),
                 # 人工試験用固定値。実機用上限ではない。
                 "motion_test_max_speed_mps": 1.0,
                 "motion_test_max_yaw_rad_s": 2.0,
             }],
             output="screen", on_exit=[stop_all("CAN receiver exited")]),
        Node(package="balancing_web", executable="monitor", namespace=namespace,
             condition=UnlessCondition(test_mode),
             arguments=["--host", LaunchConfiguration("web_host"),
                        "--port", LaunchConfiguration("web_port"),
                        "--bag-dir", LaunchConfiguration("bag_dir"), *age_args],
             output="screen", sigterm_timeout="12", sigkill_timeout="3",
             on_exit=[stop_all("Web monitor exited")]),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", namespace=namespace,
             condition=IfCondition(test_mode),
             parameters=[str(Path(get_package_share_directory("balancing_bringup")) /
                             "config" / "manual_twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel_mux")], output="screen",
             on_exit=[stop_all("test mux exited")]),
        Node(package="balancing_bringup", executable="manual_command_guard",
             name="manual_command_guard", namespace=namespace, condition=IfCondition(test_mode),
             output="screen", on_exit=[stop_all("test guard exited")]),
    ])
