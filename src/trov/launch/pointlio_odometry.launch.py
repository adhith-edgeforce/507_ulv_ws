# =============================================================================
# pointlio_odometry.launch.py  --  Point-LIO lidar-inertial odometry (BACKUP 2)
# =============================================================================
# Odometry OPTION 3 of 3 -- third backup.
#
#   MID360S bringup (driver CustomMsg + relay + frames)
#   + Point-LIO               : /livox/lidar + /livox/imu -> /aft_mapped_to_init
#                               (camera_init -> body, body == IMU frame)
#   + lio_odom_bridge.py      : /aft_mapped_to_init -> /odometry/filtered
#                               and the odom -> base_link TF
#
#   Output topic : /odometry/filtered   (nav_msgs/Odometry)
#   Output TF    : odom -> base_link
#
# Point-LIO's own camera_init->aft_mapped TF is a separate subtree and does not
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
    default_cfg = os.path.join(pkg_share, 'config', 'point_lio_mid360.yaml')

    config_file = LaunchConfiguration('config_file')
    launch_sensor = LaunchConfiguration('launch_sensor')

    args = [
        DeclareLaunchArgument('config_file', default_value=default_cfg,
                              description='Point-LIO MID360 config'),
        DeclareLaunchArgument('launch_sensor', default_value='true',
                              description='bring up the MID360S driver+relay+TFs'),
    ]

    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'livox_mid360.launch.py')),
        condition=IfCondition(launch_sensor),
    )

    point_lio = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=[config_file, {'use_sim_time': False}],
    )

    bridge = Node(
        package='trov',
        executable='lio_odom_bridge.py',
        name='lio_odom_bridge',
        output='screen',
        parameters=[{
            'input_topic': '/aft_mapped_to_init',
            'output_topic': '/odometry/filtered',
            'lio_body_frame': 'lidar_link',  # MID360 internal IMU ~ lidar_link
            'base_frame': 'base_link',
            'odom_frame': 'odom',
            'publish_tf': True,            # odom source owns odom->base_link
            'two_d_mode': True,
            'zero_origin': True,
        }],
    )

    return LaunchDescription(args + [sensor, point_lio, bridge])
