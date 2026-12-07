"""Launch the simulated world (world_sim_node) and the sensor (s3e_node).

All parameters come from a YAML config, by default the package's
config/sim.yaml.  Pass another with  config:=/path/to/file.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("s3e_ros"), "config", "sim.yaml")
    config = LaunchConfiguration("config")
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=default_config,
            description="YAML parameters file for world_sim and s3e_node",
        ),
        Node(
            package="s3e_ros",
            executable="world_sim_node",
            name="world_sim",
            parameters=[config],
            output="screen",
        ),
        Node(
            package="s3e_ros",
            executable="s3e_node",
            name="s3e_node",
            parameters=[config],
            output="screen",
        ),
        Node(
            package="s3e_ros",
            executable="belief_view_node",
            name="belief_view",
            parameters=[config],
            output="screen",
        ),
    ])
