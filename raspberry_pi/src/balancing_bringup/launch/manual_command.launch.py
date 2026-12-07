"""手動指令選択だけを起動する。CAN・UI・モータを起動しない。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("balancing_bringup")) / "config"
    return LaunchDescription([
        Node(package="twist_mux", executable="twist_mux", name="twist_mux",
             parameters=[str(config / "manual_twist_mux.yaml")],
             remappings=[("cmd_vel_out", "cmd_vel_mux")], output="screen"),
        Node(package="balancing_bringup", executable="manual_command_guard",
             name="manual_command_guard", output="screen"),
    ])
