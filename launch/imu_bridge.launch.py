import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    """
    Right Ankle Bridge Orchestrator.
    Launches:
    1. ankle_joint_calculator (from xsens_mtw_driver)
    2. imu_bridge_node (from my_robot_sim_controller)
    """
    
    # 1. Package Paths
    my_robot_share = get_package_share_directory("my_robot_sim_controller")
    xsens_share = get_package_share_directory("xsens_mtw_driver")

    # 2. Config Paths
    default_bridge_config = os.path.join(my_robot_share, "config", "imu_bridge_params.yaml")

    # 3. Launch Arguments
    shank_id_arg = DeclareLaunchArgument(
        "shank_id",
        default_value="00B4F09E",
        description="Serial ID of the shank IMU (Standard: 00B4F09E)",
    )

    foot_id_arg = DeclareLaunchArgument(
        "foot_id",
        default_value="00B4F0A0",
        description="Serial ID of the foot IMU (Standard: 00B4F0A0)",
    )

    bridge_config_arg = DeclareLaunchArgument(
        "bridge_config",
        default_value=default_bridge_config,
        description="Path to imu_bridge_params.yaml",
    )

    # 4. Angle Calculation (XSens Side)
    angle_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(xsens_share, "launch", "ankle_joint_calculator.launch.py")
        ),
        launch_arguments={
            "shank_id": LaunchConfiguration("shank_id"),
            "foot_id": LaunchConfiguration("foot_id"),
        }.items(),
    )

    # 5. IMU Bridge (Robot Side)
    # We launch the node directly here for clarity in this single orchestrator
    bridge_node = Node(
        package="my_robot_sim_controller",
        executable="imu_bridge_node",
        name="imu_joint_bridge",
        parameters=[LaunchConfiguration("bridge_config")],
        output="screen",
    )

    # 6. Build Launch Description
    return LaunchDescription([
        shank_id_arg,
        foot_id_arg,
        bridge_config_arg,
        angle_launch,
        bridge_node,
    ])
