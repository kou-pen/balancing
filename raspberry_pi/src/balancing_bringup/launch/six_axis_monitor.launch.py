"""BOARD-PI-001: 2バス・6軸の受信監視。明示時のみ既存CAN2非常停止サービス。"""
from balancing_web.six_axis_monitor import SixAxisSelection
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, UnsetEnvironmentVariable
from launch.event_handler import BaseEventHandler
from launch.events import Shutdown, matches_action
from launch.events.process import ProcessStarted
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.events.lifecycle import ChangeState, StateTransition
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    names = ("can1_interface", "can2_interface", "rs06_ids", "rs06_host_id", "rs06_speed_ranges",
             "namespace", "web_host", "web_port", "bag_dir", "observation_max_age_ms", "bench_web_estop")
    defaults = ("", "", "", "", "", "six_axis_bench", "127.0.0.1", "8080",
                PathJoinSubstitution([EnvironmentVariable("HOME"), "balancing-bags"]), "250", "false")

    def configure(context):
        cfg = {name: LaunchConfiguration(name).perform(context) for name in names}
        a, b = cfg["can1_interface"], cfg["can2_interface"]
        if not a or not b or a == b:
            raise RuntimeError("two distinct explicit CAN interfaces required")
        if not cfg["namespace"].strip("/"):
            raise RuntimeError("nonempty bench namespace required")
        selection = SixAxisSelection.from_strings(cfg["rs06_ids"], cfg["rs06_host_id"], cfg["rs06_speed_ranges"])
        if not 1 <= int(cfg["observation_max_age_ms"]) <= 60000:
            raise ValueError("invalid observation age")
        if cfg["bench_web_estop"] not in ("true", "false"):
            raise ValueError("bench_web_estop must be true or false")
        estop = cfg["bench_web_estop"] == "true"
        if estop and cfg["web_host"] != "127.0.0.1":
            raise RuntimeError("bench ESTOP requires loopback only")
        shutdown = False
        active = set()

        def stop_all(reason):
            nonlocal shutdown
            if shutdown:
                return []
            shutdown = True
            return [EmitEvent(event=Shutdown(reason=reason))]

        receivers = [
            LifecycleNode(package="ros2_socketcan", executable="socket_can_receiver_node_exe",
                name=f"bench_can{bus}_receiver", namespace=cfg["namespace"],
                remappings=[("from_can_bus", f"bench/can{bus}/from_can_bus")],
                parameters=[{"interface": interface, "enable_can_fd": False,
                             "use_bus_time": True, "warn_on_receive_timeout": False,
                             "filters": selection.filters(bus)}],
                output="screen", on_exit=[OpaqueFunction(function=lambda c: stop_all("bench receiver exited"))])
            for bus, interface in ((1, a), (2, b))
        ]
        web = Node(package="balancing_web", executable="monitor", namespace=cfg["namespace"],
            arguments=["--host", cfg["web_host"], "--port", cfg["web_port"], "--bag-dir", cfg["bag_dir"],
                       "--observation-max-age-ms", cfg["observation_max_age_ms"],
                       "--six-axis-rs06-ids", cfg["rs06_ids"], "--six-axis-host-id", cfg["rs06_host_id"],
                       "--six-axis-speed-ranges", cfg["rs06_speed_ranges"],
                       *(["--physical-operation-scope", "bench_estop"] if estop else [])],
            output="screen", sigterm_timeout="12", sigkill_timeout="3",
            on_exit=[OpaqueFunction(function=lambda c: stop_all("bench Web exited"))])

        class ReceiverHandler(BaseEventHandler):
            def __init__(self):
                super().__init__(matcher=lambda e: isinstance(e, (ProcessStarted, StateTransition))
                                 and e.action in receivers)

            @property
            def matcher_description(self):
                return "six-axis receive lifecycle"

            @property
            def handler_description(self):
                return "configure/activate both or stop all"

            def handle(self, event, context):
                super().handle(event, context)
                if shutdown or context.is_shutdown:
                    return []
                node = event.action
                def transition(number):
                    return [EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(node),
                                                        transition_id=number))]
                if isinstance(event, ProcessStarted):
                    return transition(Transition.TRANSITION_CONFIGURE)
                s, g = event.start_state, event.goal_state
                if (s, g) == ("configuring", "inactive"):
                    return transition(Transition.TRANSITION_ACTIVATE)
                if (s, g) == ("activating", "active"):
                    if node not in active:
                        active.add(node)
                        if len(active) == 2:
                            return [web]
                if (s, g) in (("configuring", "unconfigured"), ("activating", "inactive"),
                              ("active", "deactivating")) or g in ("errorprocessing", "shuttingdown"):
                    return stop_all("bench receiver lifecycle failure")
                return []

        # 2端点がACTIVEとなってからWebを起動する。既存CANの設定変更はしない。
        stop_node = Node(package="balancing_can", executable="balancing_can_receive",
            namespace=cfg["namespace"], parameters=[{"stop_can_interface": b, "bench_estop_only": True}],
            output="screen", on_exit=[OpaqueFunction(function=lambda c: stop_all("bench ESTOP service exited"))])
        return [RegisterEventHandler(ReceiverHandler()), *receivers, *([stop_node] if estop else [])]

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in zip(names, defaults)],
        UnsetEnvironmentVariable("ZENOH_SESSION_CONFIG_URI"),
        UnsetEnvironmentVariable("ZENOH_ROUTER_CONFIG_URI"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"),
        SetEnvironmentVariable("ZENOH_ROUTER_CHECK_ATTEMPTS", "-1"),
        SetEnvironmentVariable("ZENOH_CONFIG_OVERRIDE",
            'mode="peer";connect/endpoints=[];listen/endpoints=["tcp/127.0.0.1:0"];'
            'scouting/multicast/enabled=true;scouting/multicast/interface="127.0.0.1"'),
        OpaqueFunction(function=configure),
    ])
