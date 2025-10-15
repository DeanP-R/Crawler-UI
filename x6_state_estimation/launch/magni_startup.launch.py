from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # --- Paths ---
    x6_driver_share = FindPackageShare("x6_driver")
    x6_state_share = FindPackageShare("x6_state_estimation")
    mecanum_share = get_package_share_directory("mecanum_odometry")
    odom_yaml = os.path.join(mecanum_share, "config", "params.yaml")

    urdf_file = PathJoinSubstitution([x6_driver_share, "urdf", "robot_4motors.urdf.xacro"])
    controllers_yaml = PathJoinSubstitution([x6_driver_share, "config", "controllers_4motors.yaml"])
    joy_config = PathJoinSubstitution([x6_driver_share, "config", "logitech_f310.yaml"])
    ekf_yaml = PathJoinSubstitution([mecanum_share, "config", "ekf_params_v2.yaml"])

    # --- Robot Description ---
    robot_description = {"robot_description": Command([FindExecutable(name="xacro"), " ", urdf_file])}

    # === Core Robot + Controllers ===
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        output="screen"
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controllers_yaml],
        output="screen"
    )

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-type", "joint_state_broadcaster/JointStateBroadcaster",
        ],
        output="screen",
    )

    mecanum_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "four_mecanum_controller",
            "--controller-manager", "/controller_manager",
            "--controller-type", "mecanum_drive_controller/MecanumDriveController",
        ],
        output="screen",
    )

    # === Teleop (remap to arbiter input, not controller) ===
    teleop_node = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="teleop_twist_joy_node",
        parameters=[joy_config],
        remappings=[("/cmd_vel", "/cmd_teleop")],
        output="screen",
    )

    # === IMU Drivers ===
    front_imu = Node(
        package="mpu6050_driver",
        executable="imu_driver",
        name="front_imu",
        namespace="front",
        parameters=[{
            "i2c_bus": "/dev/i2c-10",
            "i2c_address": 0x68,
            "frame_id": "imu_front",
            "publish_rate_hz": 100
        }],
        output="screen"
    )

    rear_imu = Node(
        package="mpu6050_driver",
        executable="imu_driver",
        name="rear_imu",
        namespace="rear",
        parameters=[{
            "i2c_bus": "/dev/i2c-2",
            "i2c_address": 0x68,
            "frame_id": "imu_rear",
            "publish_rate_hz": 100
        }],
        output="screen"
    )

    # === Static TFs ===
    front_imu_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="front_imu_tf",
        arguments=["0.382", "0", "0", "0", "0", "0", "base_link", "imu_front"]
    )

    rear_imu_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="rear_imu_tf",
        arguments=["-0.382", "0", "0", "0", "0", "0", "base_link", "imu_rear"]
    )

    map_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_tf",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"]
    )

    # === Mecanum Odometry + EKF ===
    print(f"[LAUNCH DEBUG] Loading odometry parameters from: {odom_yaml}")

    mecanum_odom_node = Node(
        package="mecanum_odometry",
        executable="mecanum_odom_node",
        name="mecanum_odom_node",
        output="screen",
        parameters=[odom_yaml],
    )

    mecanum_ekf_node = Node(
        package="mecanum_odometry",
        executable="mecanum_ekf_node_v2",
        name="mecanum_ekf_node_v2",
        output="screen",
        parameters=[ekf_yaml],
        remappings=[
            ("/imu/fused", "/imu/fused"),
            ("/odom", "/odom"),
        ]
    )

    # === IMU Fusion ===
    imu_fusion_node = Node(
        package="imu_fusion",
        executable="imu_fusion_node",
        name="imu_fusion_node",
        output="screen",
        parameters=[{
            "front_topic": "/front/data_raw",
            "rear_topic": "/rear/data_raw",
            "out_topic": "/imu/fused",
            "out_frame_id": "imu_fused",
            "orientation_mode": "slerp",
            "lp_alpha": 0.2
        }]
    )

    # === Command Arbiter ===
    arbiter_node = Node(
        package="x6_driver",
        executable="command_arbiter",
        name="command_arbiter",
        output="screen"
    )

    # === Path Planner (remap to arbiter input, not controller) ===
    planner_node = Node(
        package="x6_state_estimation",
        executable="path_planner",
        name="path_planner",
        output="screen",
        parameters=[PathJoinSubstitution([
            FindPackageShare("x6_state_estimation"), "config", "planner_params.yaml"
        ])],
        remappings=[("/cmd_vel", "/cmd_auto")]
    )

    # === Bring-up order ===
    return LaunchDescription([
        rsp,
        ros2_control_node,
        jsb_spawner,
        mecanum_spawner,
        teleop_node,
        front_imu,
        rear_imu,
        front_imu_tf,
        rear_imu_tf,
        map_tf,
        arbiter_node,
        imu_fusion_node,
        mecanum_odom_node,
        mecanum_ekf_node,
        planner_node
    ])
