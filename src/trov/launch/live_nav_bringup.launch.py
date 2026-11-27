# =============================================================================
# live_nav_bringup.launch.py  --  everything for a Nav2 test on the 507 ULV
# =============================================================================
#   live_localization_test.launch.py : IMU, bridge, lidar, ekf_pointlio, localizer, guard
#   navigation.launch.py             : Nav2, started nav_delay seconds later so the
#                                      localizer and costmap inputs are up first
#
#   ros2 launch trov live_nav_bringup.launch.py
#
# Start with the vehicle still, DISARMED, parked at the saved start spot (or send
# the pose in RViz). Nav2 only moves the vehicle in AUTO + ARMED, after a goal.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    trov_launch = os.path.join(get_package_share_directory('trov'), 'launch')

    args = [
        DeclareLaunchArgument('map_path',
                              default_value=os.path.expanduser('~/ulv_ws/map.pcd')),
        DeclareLaunchArgument('odom_source', default_value='ekf_pointlio'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyIMU'),
        DeclareLaunchArgument('nav_delay', default_value='20.0',
                              description='seconds to wait before starting Nav2'),
    ]

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_launch, 'live_localization_test.launch.py')),
        launch_arguments={
            'map_path': LaunchConfiguration('map_path'),
            'odom_source': LaunchConfiguration('odom_source'),
            'imu_port': LaunchConfiguration('imu_port'),
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(trov_launch, 'navigation.launch.py')))

    return LaunchDescription(args + [
        GroupAction([localization], scoped=True),
        TimerAction(period=LaunchConfiguration('nav_delay'),
                    actions=[GroupAction([navigation], scoped=True)]),
    ])
