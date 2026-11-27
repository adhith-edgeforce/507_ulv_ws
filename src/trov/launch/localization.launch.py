# =============================================================================
# localization.launch.py  --  map-based localization (lidar_localization_ros2)
# =============================================================================
# The full online pipeline:
#
#   MID360S bringup (driver CustomMsg + relay + frames)   -> owns base_link->lidar_link->imu_link
#   + odometry source (default ekf_pointlio)              -> owns odom -> base_link
#   + lidar_localization_ros2 (NDT/GICP, lifecycle node)  -> owns map  -> odom
#
# Result: a complete map -> odom -> base_link TF tree against a prior PCD map.
#
#   map_path     : the .pcd built by mapping.launch.py (default trov/maps/map.pcd)
#   odom_source  : ekf_pointlio (default) | fastlio | pointlio | ekf
#
# The localizer consumes /livox/points (relay) + /livox/imu, and is told NOT to
# publish its own base_link->lidar / base_link->imu TFs -- the sensor bringup
# owns those, so there is no TF fight.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    trov_share = get_package_share_directory('trov')
    loc_share = get_package_share_directory('lidar_localization_ros2')

    default_loc_params = os.path.join(trov_share, 'config', 'lidar_localization_mid360.yaml')
    default_map = os.path.join(trov_share, 'maps', 'map.pcd')

    map_path = LaunchConfiguration('map_path')
    loc_params = LaunchConfiguration('localization_param_dir')
    odom_source = LaunchConfiguration('odom_source')
    launch_sensor = LaunchConfiguration('launch_sensor')

    args = [
        DeclareLaunchArgument('map_path', default_value=default_map,
                              description='prior PCD map from mapping.launch.py'),
        DeclareLaunchArgument('localization_param_dir', default_value=default_loc_params,
                              description='lidar_localization params'),
        DeclareLaunchArgument('odom_source', default_value='ekf_pointlio',
                              description='odom -> base_link source: fastlio | pointlio | ekf | ekf_pointlio'),
        DeclareLaunchArgument('launch_sensor', default_value='true',
                              description='bring up the MID360S driver+relay+TFs'),
    ]

    # --- MID360S sensor bringup (owns the sensor static TFs) -----------------
    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'livox_mid360.launch.py')),
        condition=IfCondition(launch_sensor),
    )

    # --- Odometry source (owns odom -> base_link); sensor already up ---------
    odom_fastlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'fastlio_odometry.launch.py')),
        launch_arguments={'launch_sensor': 'false'}.items(),
        condition=LaunchConfigurationEquals('odom_source', 'fastlio'),
    )
    odom_pointlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'pointlio_odometry.launch.py')),
        launch_arguments={'launch_sensor': 'false'}.items(),
        condition=LaunchConfigurationEquals('odom_source', 'pointlio'),
    )
    odom_ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'ekf_odometry.launch.py')),
        condition=LaunchConfigurationEquals('odom_source', 'ekf'),
    )
    odom_ekf_pointlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'ekf_pointlio_odometry.launch.py')),
        launch_arguments={'launch_sensor': 'false'}.items(),
        condition=LaunchConfigurationEquals('odom_source', 'ekf_pointlio'),
    )

    # --- Map-based localizer (owns map -> odom) ------------------------------
    # Reuse the package's tested lifecycle launch. Disable its sensor static TFs
    # (the bringup owns them) and point it at our config / map / topics.
    localizer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'mid360_legged_localization.launch.py')),
        launch_arguments={
            'localization_param_dir': loc_params,
            'map_path': map_path,
            'cloud_topic': '/livox/points',
            'imu_topic': '/livox/imu',
            'global_frame_id': 'map',
            'odom_frame_id': 'odom',
            'base_frame_id': 'base_link',
            'lidar_frame_id': 'lidar_link',
            'imu_frame_id': 'lidar_link',   # /livox/imu is co-located with lidar_link
            'enable_map_odom_tf': 'true',
            'publish_lidar_tf': 'false',   # sensor bringup owns base_link->lidar_link
            'publish_imu_tf': 'false',     # sensor bringup owns lidar_link->imu_link
        }.items(),
    )

    return LaunchDescription(
        args + [sensor, odom_fastlio, odom_pointlio, odom_ekf,
                odom_ekf_pointlio, localizer])
