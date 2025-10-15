from launch import LaunchDescription
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
x6_state_share = FindPackageShare("x6_state_estimation")

ekf_yaml = PathJoinSubstitution([x6_state_share, "config", "ekf.yaml"])

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[{"use_sim_time": False},
                        ekf_yaml]
        ),
    ])
