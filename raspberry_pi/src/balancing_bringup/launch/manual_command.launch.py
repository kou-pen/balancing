"""手動指令選択だけを起動する。CAN・UI・モータを起動しない。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("balancing_bringup")) / "config"
    return LaunchDescription([
        # DDSの代わりにZenoh RMWを直接使用する。router不要・同一Pi内のpeer探索。
        UnsetEnvironmentVariable("ZENOH_SESSION_CONFIG_URI"),
        UnsetEnvironmentVariable("ZENOH_ROUTER_CONFIG_URI"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_zenoh_cpp"),
        SetEnvironmentVariable("ZENOH_ROUTER_CHECK_ATTEMPTS", "-1"),
        SetEnvironmentVariable("ZENOH_CONFIG_OVERRIDE",
                               'mode="peer";connect/endpoints=[];listen/endpoints=["tcp/127.0.0.1:0"];'
                               'scouting/multicast/enabled=true;scouting/multicast/interface="127.0.0.1"'),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux",
             parameters=[str(config / "manual_twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel")], output="screen"),
    ])
