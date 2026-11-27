# =============================================================================
# live_localization_test.launch.py  --  one launch for a manual RC drive test
# =============================================================================
# Starts everything needed to test odometry and localization on the 507 ULV:
#
#   hwt605 IMU                 -> /imu/data     (on /dev/ttyIMU, the udev alias)
#   closed_loop_bridge         -> /wheel/odom   (publish_tf false, the EKF owns TF)
#   localization.launch.py     -> lidar, ekf_pointlio odometry, map localizer
#   odom_guard                 -> /odom_guard/status
#
# Same four things as Step 5 of transferrable.txt. Start it with the vehicle
# still and the RC ready. Then send a start pose: the localizer ignores scans
# until /initialpose arrives.
#
#   ros2 launch trov live_localization_test.launch.py
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    trov_share = get_package_share_directory('trov')
    bridge_share = get_package_share_directory('rover_bridge')
    imu_share = get_package_share_directory('hwt605_driver_fast')

    args = [
        DeclareLaunchArgument('map_path',
                              default_value=os.path.expanduser('~/ulv_ws/map2.pcd'),
                              description='prior PCD map'),
        DeclareLaunchArgument('odom_source', default_value='ekf_pointlio',
                              description='ekf_pointlio | fastlio | pointlio | ekf'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyIMU',
                              description='hwt605 serial port'),
    ]

    imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(imu_share, 'launch', 'hwt605.launch.py')),
        launch_arguments={'port': LaunchConfiguration('imu_port')}.items(),
    )

    bridge = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bridge_share, 'launch', 'closed_loop_bridge_launch.py')),
        launch_arguments={'publish_tf': 'false'}.items(),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'localization.launch.py')),
        launch_arguments={
            'map_path': LaunchConfiguration('map_path'),
            'odom_source': LaunchConfiguration('odom_source'),
        }.items(),
    )

    guard = Node(
        package='rover_bridge',
        executable='odom_guard',
        name='odom_guard',
        output='screen',
    )

    # The scopes matter: hwt605.launch.py declares frame_id:=imu_link, and without
    # a scope that value reaches livox_mid360.launch.py and the lidar driver.
    return LaunchDescription(args + [
        GroupAction([imu], scoped=True),
        GroupAction([bridge], scoped=True),
        localization,
        guard,
    ])
