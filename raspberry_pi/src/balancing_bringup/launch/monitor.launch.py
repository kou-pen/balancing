"""BOARD-PI-001: 通常は受信監視。明示停止モードまたは隔離試験を分離して起動。"""
import json
import os
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, UnsetEnvironmentVariable, SetLaunchConfiguration
from balancing_web.motor_feedback import BenchSelection
from balancing_web.manual_input_test import PhysicalMotionLimits
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handler import BaseEventHandler
from launch.events import Shutdown, matches_action
from launch.events.process import ProcessStarted
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution, NotEqualsSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.events.lifecycle import ChangeState
from launch_ros.events.lifecycle import StateTransition
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    shutdown_requested = False
    test_mode = LaunchConfiguration("isolated_operation_test")
    stop_mode = LaunchConfiguration("physical_stop_only")
    operation_mode = LaunchConfiguration("physical_operation")
    power_bench = LaunchConfiguration("physical_power_bench")
    physical_motion = LaunchConfiguration("physical_motion_verified")
    physical_web = LaunchConfiguration("physical_web_operation")
    web_motion = LaunchConfiguration("physical_web_motion")
    bench_estop_if = LaunchConfiguration("bench_estop_can_interface")
    # 同じ起動引数をCANとWebへ渡し、表示と照合の期限を揃える。
    age_names = ("status_max_age_ms", "observation_max_age_ms", "response_max_age_ms")
    age_params = {name: ParameterValue(LaunchConfiguration(name), value_type=int) for name in age_names}
    age_args = [arg for name in age_names for arg in
                ("--" + name.replace("_", "-"), LaunchConfiguration(name))]
    bench_names = ("bench_motor", "bench_motor_id", "bench_host_id", "bench_speed_range", "bench_report_type")
    bench_args = [arg for name in bench_names for arg in
                  ("--" + name.replace("_", "-"), LaunchConfiguration(name))]
    normal_filters = "00047c01:DFFFFFFF,0004bc01:DFFFFFFF,0840bc03:DFFFFFFF,08408c04:DFFFFFFF,08804c06:DFFFFFFF,0cc04c01:DFFFFFFF,0cc04c02:DFFFFFFF,0cc04c03:DFFFFFFF,0cc04c04:DFFFFFFF,0cc04c05:DFFFFFFF,0cc04c06:DFFFFFFF,0cc04c07:DFFFFFFF,0cc04c08:DFFFFFFF,0cc04c09:DFFFFFFF,#000001C5"

    def configure_bench(context):
        selection = BenchSelection.from_strings(*(LaunchConfiguration(n).perform(context) for n in bench_names))
        if selection is not None and (IfCondition(test_mode).evaluate(context) or IfCondition(stop_mode).evaluate(context) or IfCondition(operation_mode).evaluate(context) or IfCondition(power_bench).evaluate(context)):
            raise RuntimeError("bench monitor is incompatible with operation test")
        stop_if = bench_estop_if.perform(context)
        if stop_if:
            motor_if = LaunchConfiguration("can_interface").perform(context)
            if (selection is None or not motor_if or LaunchConfiguration("web_host").perform(context) != "127.0.0.1"
                    or IfCondition(physical_web).evaluate(context) or IfCondition(web_motion).evaluate(context)
                    or any(IfCondition(mode).evaluate(context) for mode in (test_mode, stop_mode, operation_mode, power_bench, physical_motion))):
                raise RuntimeError("bench ESTOP requires explicit bench observation and loopback only")
            if (selection.motor == "rs06") == (motor_if == stop_if):
                raise RuntimeError("bench ESTOP CAN2 must differ from RS06 CAN1 and match C620 CAN2")
        return [SetLaunchConfiguration("monitor_rx_filters", selection.filters() if selection else normal_filters),
                SetLaunchConfiguration("bench_estop_enabled", "true" if stop_if else "false")]

    def configure_stop(context):
        stop = IfCondition(stop_mode).evaluate(context)
        operate = IfCondition(operation_mode).evaluate(context)
        test = IfCondition(test_mode).evaluate(context)
        bench = IfCondition(power_bench).evaluate(context)
        if sum((stop, operate, test, bench)) > 1:
            raise RuntimeError("physical operation, power bench, stop-only and isolated test are exclusive")
        if IfCondition(physical_motion).evaluate(context) and not operate:
            raise RuntimeError("physical motion requires physical operation mode")
        interface = LaunchConfiguration("can_interface").perform(context)
        if (stop or operate or bench) and not interface:
            raise RuntimeError("physical operation requires an explicit CAN interface")
        web = IfCondition(physical_web).evaluate(context)
        # 操作サービスの明示起動だけではWeb操作を公開しない。独立opt-inとloopbackを必須とする。
        if web and (not (stop or operate or bench) or test or LaunchConfiguration("web_host").perform(context) != "127.0.0.1"):
            raise RuntimeError("physical Web operation requires an explicit physical mode and loopback HTTP")
        motion = IfCondition(web_motion).evaluate(context)
        timeout = 0.0
        if motion:
            if not (web and operate and IfCondition(physical_motion).evaluate(context)):
                raise RuntimeError("physical Web motion requires explicit robot Web operation and verified motion")
            limits = PhysicalMotionLimits(
                float(LaunchConfiguration("physical_motion_max_speed_mps").perform(context)),
                float(LaunchConfiguration("physical_motion_max_yaw_rad_s").perform(context)),
                int(LaunchConfiguration("physical_motion_max_age_ms").perform(context)))
            timeout = limits.age_ms / 1000
        bench_stop = bool(bench_estop_if.perform(context))
        return [SetLaunchConfiguration("physical_web_mux_timeout_s", str(timeout)),
                SetLaunchConfiguration("stop_can_interface", bench_estop_if.perform(context) if bench_stop else interface if stop else ""),
                SetLaunchConfiguration("operation_can_interface", interface if (operate or bench) else ""),
                SetLaunchConfiguration("physical_web_scope", "bench_estop" if bench_stop else "power" if bench else "stop" if stop else "robot"),
                SetLaunchConfiguration("read_only_web", "false" if (test or web or bench_stop) else "true")]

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
            # v1の他基板からの状態・応答・停止通知。標準IDのC620と未使用診断IDをkernelで除外。
            # EFF/RTRを含む完全一致、別に実エラー限定のCAN error mask(#000001C5)を指定。
            "filters": ParameterValue(LaunchConfiguration("monitor_rx_filters"), value_type=str),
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
    physical_web_node = Node(package="balancing_web", executable="monitor", namespace=namespace,
                    arguments=["--host", "127.0.0.1", "--port", LaunchConfiguration("web_port"),
                               "--bag-dir", LaunchConfiguration("bag_dir"), *age_args, *bench_args,
                               "--physical-operation-scope", LaunchConfiguration("physical_web_scope"),
                               "--physical-web-motion", web_motion,
                               "--physical-motion-max-speed-mps", LaunchConfiguration("physical_motion_max_speed_mps"),
                               "--physical-motion-max-yaw-rad-s", LaunchConfiguration("physical_motion_max_yaw_rad_s"),
                               "--physical-motion-max-age-ms", LaunchConfiguration("physical_motion_max_age_ms")],
                    output="screen", sigterm_timeout="12", sigkill_timeout="3",
                    on_exit=[stop_all("Physical Web monitor exited")])
    active = set()

    def transport_active(context, label):
        # HTTP操作を公開するのは全3端点のactive成立後。一部だけ開始した状態で
        # 操作受付を開始しない。終了要求後の遅延通知でもWebを起動しない。
        if context.is_shutdown or shutdown_requested or label in active:
            return []
        active.add(label)
        if IfCondition(test_mode).evaluate(context) and active == {"receiver", "motion", "operation"}:
            return [test_web]
        # 実機操作は既存の直接SocketCANサービスへ委譲するため、受信端点のみ必要。
        if (IfCondition(physical_web).evaluate(context) or bench_estop_if.perform(context)) and label == "receiver":
            return [physical_web_node]
        return []

    transport = [receiver, *senders]
    labels = dict(zip(transport, ("receiver", "motion", "operation")))

    class LifecycleHandler(BaseEventHandler):
        def __init__(self):
            super().__init__(matcher=lambda event: (
                isinstance(event, (ProcessStarted, StateTransition)) and event.action in labels))

        @property
        def matcher_description(self):
            return "ProcessStarted or StateTransition for SocketCAN lifecycle nodes"

        @property
        def handler_description(self):
            return "configure, activate, or stop_all on lifecycle failure"

        def handle(self, event, context):
            super().handle(event, context)
            node = event.action
            label = labels[node]
            if isinstance(event, ProcessStarted):
                return [EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_CONFIGURE))]
            s, g = event.start_state, event.goal_state
            if (s, g) == ("configuring", "inactive"):
                return [EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE))]
            if (s, g) == ("activating", "active"):
                return transport_active(context, label)
            reason = {
                ("configuring", "unconfigured"): "configure failed",
                ("activating", "inactive"): "activate failed",
                ("active", "deactivating"): "deactivated",
            }.get((s, g)) or (
                "shutting down" if g == "shuttingdown" else
                "lifecycle error" if g == "errorprocessing" else None)
            if reason is not None:
                return shutdown_once(context, f"SocketCAN {label} {reason}")
            return None

    handlers = [RegisterEventHandler(LifecycleHandler())]
    # 管理対象ノードの終了時には残りも停止し、Web側が記録を確定する。
    return LaunchDescription([
        DeclareLaunchArgument("isolated_operation_test", default_value="false", choices=["false", "true"],
                              description="Artificial full-path test in isolated vcan namespace only"),
        DeclareLaunchArgument("physical_stop_only", default_value="false", choices=["false", "true"],
                              description="Explicit stop-only ROS service; no drive commands or Web operation"),
        DeclareLaunchArgument("physical_operation", default_value="false", choices=["false", "true"],
                              description="Explicit typed physical CAN operation service; no raw sender"),
        DeclareLaunchArgument("physical_power_bench", default_value="false", choices=["false", "true"],
                              description="Explicit F303-only bench; physically isolate all drive hardware"),
        DeclareLaunchArgument("physical_web_operation", default_value="false", choices=["false", "true"],
                              description="Explicit loopback-only typed Web operation"),
        DeclareLaunchArgument("physical_web_motion", default_value="false", choices=["false", "true"],
                              description="Explicit manual Web motion; requires verified motion bounds"),
        DeclareLaunchArgument("physical_motion_verified", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("physical_motion_max_speed_mps", default_value="0.0"),
        DeclareLaunchArgument("physical_motion_max_yaw_rad_s", default_value="0.0"),
        DeclareLaunchArgument("physical_motion_max_age_ms", default_value="0"),
        DeclareLaunchArgument("bench_estop_can_interface", default_value="",
                              description="Explicit bench CAN2 ESTOP only; loopback HTTP, no start"),
        DeclareLaunchArgument("bench_motor", default_value="off", choices=["off", "c620", "rs06"]),
        *[DeclareLaunchArgument(name, default_value="") for name in bench_names[1:]],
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
        OpaqueFunction(function=configure_bench),
        OpaqueFunction(function=configure_stop),
        OpaqueFunction(function=check_test_environment),
        *handlers, *transport,
        Node(package="balancing_can", executable="balancing_can_receive",
             namespace=namespace, parameters=[{
                 **age_params,
                 "enable_operation_test": ParameterValue(test_mode, value_type=bool),
                 "stop_can_interface": ParameterValue(LaunchConfiguration("stop_can_interface"), value_type=str),
                 "bench_estop_only": ParameterValue(LaunchConfiguration("bench_estop_enabled"), value_type=bool),
                 "operation_can_interface": ParameterValue(LaunchConfiguration("operation_can_interface"), value_type=str),
                 "power_bench_only": ParameterValue(power_bench, value_type=bool),
                 "physical_motion_verified": ParameterValue(physical_motion, value_type=bool),
                 "physical_motion_max_speed_mps": ParameterValue(LaunchConfiguration("physical_motion_max_speed_mps"), value_type=float),
                 "physical_motion_max_yaw_rad_s": ParameterValue(LaunchConfiguration("physical_motion_max_yaw_rad_s"), value_type=float),
                 "physical_motion_max_age_ms": ParameterValue(LaunchConfiguration("physical_motion_max_age_ms"), value_type=int),
                 "enable_motion_test": ParameterValue(test_mode, value_type=bool),
                 # 人工試験用固定値。実機用上限ではない。
                 "motion_test_max_speed_mps": 1.0,
                 "motion_test_max_yaw_rad_s": 2.0,
             }],
             output="screen", on_exit=[stop_all("CAN receiver exited")]),
        Node(package="balancing_web", executable="monitor", namespace=namespace,
             condition=IfCondition(LaunchConfiguration("read_only_web")),
             arguments=["--host", LaunchConfiguration("web_host"),
                        "--port", LaunchConfiguration("web_port"),
                        "--bag-dir", LaunchConfiguration("bag_dir"), *age_args, *bench_args],
             output="screen", sigterm_timeout="12", sigkill_timeout="3",
             on_exit=[stop_all("Web monitor exited")]),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", namespace=namespace,
             condition=IfCondition(test_mode),
             parameters=[str(Path(get_package_share_directory("balancing_bringup")) /
                             "config" / "manual_twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel")], output="screen",
             on_exit=[stop_all("test mux exited")]),
        # 認定済み通信期限を使用。人工試験のtimeoutを実機へ流用しない。
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", namespace=namespace,
             condition=IfCondition(web_motion),
             parameters=[str(Path(get_package_share_directory("balancing_bringup")) /
                             "config" / "manual_twist_mux.yaml"),
                         {"topics.manual.timeout": ParameterValue(LaunchConfiguration("physical_web_mux_timeout_s"), value_type=float)}],
             remappings=[("cmd_vel_out", "cmd_vel")], output="screen",
             on_exit=[stop_all("physical manual mux exited")]),
    ])
