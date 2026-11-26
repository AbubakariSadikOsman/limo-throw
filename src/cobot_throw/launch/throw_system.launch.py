import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("cobot_throw"), "config", "params.yaml")
    dry_run = LaunchConfiguration("dry_run")
    return LaunchDescription(
        [
            DeclareLaunchArgument("dry_run", default_value="false", description="Run without hardware"),
            Node(package="cobot_throw", executable="driver_node", name="cobot_driver",
                 parameters=[params, {"dry_run": dry_run}], output="screen"),
            Node(package="cobot_throw", executable="throw_node", name="throw_node",
                 parameters=[params], output="screen"),
        ]
    )
