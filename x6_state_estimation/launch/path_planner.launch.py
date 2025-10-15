from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="x6_state_estimation",
            executable="path_planner",
            name="path_planner",
            output="screen"
        )
    ])
