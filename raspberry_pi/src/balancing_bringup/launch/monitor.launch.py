"""BOARD-PI-001: 状態監視と記録だけの部分起動。既存Zenoh routerを利用する。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, SetEnvironmentVariable
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, EnvironmentVariable, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    # どちらかが終了したら残ったノードも停止する。正常終了時はWeb側が記録を確定する。
    # 操作試験フラグやCANポートの引数は設けず、実機送信への入口を作らない。
    return LaunchDescription([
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
        Node(package="balancing_can", executable="balancing_can_receive",
             namespace=namespace, parameters=[{"enable_operation_test": False}],
             output="screen", on_exit=[EmitEvent(event=Shutdown(reason="CAN receiver exited"))]),
        Node(package="balancing_web", executable="monitor", namespace=namespace,
             arguments=["--host", LaunchConfiguration("web_host"),
                        "--port", LaunchConfiguration("web_port"),
                        "--bag-dir", LaunchConfiguration("bag_dir")],
             output="screen", sigterm_timeout="12", sigkill_timeout="3",
             on_exit=[EmitEvent(event=Shutdown(reason="Web monitor exited"))]),
    ])
