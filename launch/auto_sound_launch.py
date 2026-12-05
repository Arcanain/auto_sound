import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("auto_sound")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(package_share, "config", "params.yaml"),
            ),
            # Kept for compatibility with the previous launch command.
            # RViz is no longer started by this package.
            DeclareLaunchArgument("use_rviz", default_value="false"),
            Node(
                package="auto_sound",
                executable="auto_sound",
                name="auto_sound_node",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
