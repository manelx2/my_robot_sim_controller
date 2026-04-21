import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # Get package shares dynamically (WORKS in host + container)
    my_robot_share = get_package_share_directory("my_robot_sim_controller")
    xsens_share = get_package_share_directory("xsens_mtw_driver")

    # Config files inside your source workspace (fallback-safe)
    default_xsens_config = os.path.join(
        xsens_share,
        "config",
        "params.yaml"
    )

    default_bridge_config = os.path.join(
        my_robot_share,
        "config",
        "imu_joint_bridge.yaml"
    )

    xsens_config_arg = DeclareLaunchArgument(
        "xsens_config",
        default_value=default_xsens_config,
        description="Path to xsens_mtw_driver params.yaml",
    )

    bridge_config_arg = DeclareLaunchArgument(
        "bridge_config",
        default_value=default_bridge_config,
        description="Path to imu_joint_bridge.yaml",
    )

    angle_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(xsens_share, "launch", "xsens_mtw_ankle_angle.launch.py")
        ),
        launch_arguments={
            "config": LaunchConfiguration("xsens_config")
        }.items(),
    )

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(my_robot_share, "launch", "imu_bridge.launch.py")
        ),
        launch_arguments={
            "config": LaunchConfiguration("bridge_config")
        }.items(),
    )

    return LaunchDescription([
        xsens_config_arg,
        bridge_config_arg,
        angle_launch,
        bridge_launch,
    ])