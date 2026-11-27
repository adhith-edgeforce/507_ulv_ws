# =============================================================================
# fastlio_odometry.launch.py  --  FAST-LIO2 lidar-inertial odometry (PRIMARY)
# =============================================================================
# Odometry OPTION 2 of 3 -- the PRIMARY source.
#
#   MID360S bringup (driver CustomMsg + relay + frames)
#   + FAST-LIO2               : /livox/lidar + /livox/imu -> /Odometry
#                               (camera_init -> body, body == IMU frame)
#   + lio_odom_bridge.py      : /Odometry -> /odometry/filtered
#                               and the odom -> base_link TF
#
#   Output topic : /odometry/filtered   (nav_msgs/Odometry)
#   Output TF    : odom -> base_link
#
# FAST-LIO's own camera_init->body TF is a separate subtree and does not
# conflict with odom->base_link (owned by the bridge).
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('trov')
    default_cfg = os.path.join(pkg_share, 'config', 'fast_lio_mid360.yaml')

    config_file = LaunchConfiguration('config_file')
    launch_sensor = LaunchConfiguration('launch_sensor')

    args = [
        DeclareLaunchArgument('config_file', default_value=default_cfg,
                              description='FAST-LIO MID360 config'),
        DeclareLaunchArgument('launch_sensor', default_value='true',
                              description='bring up the MID360S driver+relay+TFs'),
    ]

    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'livox_mid360.launch.py')),
        condition=IfCondition(launch_sensor),
    )

    fast_lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='laser_mapping',
        output='screen',
        parameters=[config_file, {'use_sim_time': False}],
    )

    # Convert FAST-LIO's IMU-frame pose into standard odom -> base_link.
    bridge = Node(
        package='trov',
        executable='lio_odom_bridge.py',
        name='lio_odom_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/Odometry',
            'output_topic': '/odometry/filtered',
            'lio_body_frame': 'lidar_link',  # MID360 internal IMU ~ lidar_link
            'base_frame': 'base_link',
            'odom_frame': 'odom',
            'publish_tf': True,            # odom source owns odom->base_link
            'two_d_mode': True,
            'zero_origin': True,
        }],
    )

    return LaunchDescription(args + [sensor, fast_lio, bridge])
