# =============================================================================
# ekf_odometry.launch.py  --  wheel + IMU odometry (robot_localization EKF)
# =============================================================================
# Odometry OPTION 1 of 3 (dead-reckoning baseline).
# Fuses /wheel/odom (rover_bridge) + imu/data (hwt605) -> odom -> base_link.
#
#   Output topic : /odometry/filtered   (nav_msgs/Odometry)
#   Output TF    : odom -> base_link
#
# No lidar is involved, so the MID360S bringup is NOT included here. Run this
# standalone to evaluate wheel+IMU odometry on its own.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('trov')
    default_params = os.path.join(pkg_share, 'config', 'ekf.yaml')

    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='EKF parameter file'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),

        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[params_file, {'use_sim_time': use_sim_time}],
            remappings=[('odometry/filtered', '/odometry/filtered')],
        ),
    ])
