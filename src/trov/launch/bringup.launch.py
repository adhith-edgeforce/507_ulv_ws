# =============================================================================
# bringup.launch.py  --  combined HARDWARE bringup for the MID360S stack
# =============================================================================
# This is the real-robot counterpart to bringup_indoor.launch.py (which is the
# Gazebo SIMULATION bringup and is left untouched). It composes the full
# operational pipeline in one entry point:
#
#   robot_state_publisher (trov.urdf.xacro)   -> owns ALL robot TFs
#                                                (base_link -> ... -> lidar_link,
#                                                 base_link -> ... -> imu_link)
#   + MID360S sensor bringup (sensor TFs OFF)  -> /livox/lidar, /livox/imu,
#                                                 /livox/points
#   + odometry source (default ekf_pointlio)   -> odom -> base_link
#   + lidar_localization (optional)            -> map  -> odom
#
# Because robot_state_publisher owns the sensor frames here, the sensor
# bringup's own placeholder static TFs are disabled (publish_sensor_tf:=false).
# Set the real lidar mounting in description/trov.urdf.xacro (lidar_joint).
#
# Examples:
#   ros2 launch trov bringup.launch.py                       # ekf_pointlio + localize
#   ros2 launch trov bringup.launch.py localize:=false       # odometry only
#   ros2 launch trov bringup.launch.py odom_source:=pointlio
#   ros2 launch trov bringup.launch.py map_path:=/abs/path/map.pcd
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    trov_share = get_package_share_directory('trov')
    loc_share = get_package_share_directory('lidar_localization_ros2')

    xacro_file = os.path.join(trov_share, 'description', 'trov.urdf.xacro')
    default_loc_params = os.path.join(trov_share, 'config', 'lidar_localization_mid360.yaml')
    default_map = os.path.join(trov_share, 'maps', 'map.pcd')

    odom_source = LaunchConfiguration('odom_source')
    localize = LaunchConfiguration('localize')
    map_path = LaunchConfiguration('map_path')
    loc_params = LaunchConfiguration('localization_param_dir')
    use_rviz = LaunchConfiguration('rviz')

    args = [
        DeclareLaunchArgument('odom_source', default_value='ekf_pointlio',
                              description='odom -> base_link source: fastlio | pointlio | ekf | ekf_pointlio'),
        DeclareLaunchArgument('localize', default_value='true',
                              description='also run map-based localization (needs a map_path)'),
        DeclareLaunchArgument('map_path', default_value=default_map,
                              description='prior PCD map for localization'),
        DeclareLaunchArgument('localization_param_dir', default_value=default_loc_params,
                              description='lidar_localization params'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='open RViz'),
    ]

    # --- robot model: owns every robot TF (incl. sensor frames) --------------
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str),
            'use_sim_time': False,
        }],
    )
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': False}],
    )

    # --- MID360S sensor (driver + relay); RSP owns the frames ----------------
    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(trov_share, 'launch', 'livox_mid360.launch.py')),
        launch_arguments={'publish_sensor_tf': 'false'}.items(),
    )

    # --- odometry (owns odom -> base_link); sensor already up ----------------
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

    # --- map-based localizer (owns map -> odom), optional --------------------
    localizer = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, 'launch', 'mid360_legged_localization.launch.py')),
        condition=IfCondition(localize),
        launch_arguments={
            'localization_param_dir': loc_params,
            'map_path': map_path,
            'cloud_topic': '/livox/points',
            'imu_topic': '/livox/imu',
            'global_frame_id': 'map',
            'odom_frame_id': 'odom',
            'base_frame_id': 'base_link',
            'lidar_frame_id': 'lidar_link',
            'imu_frame_id': 'lidar_link',
            'enable_map_odom_tf': 'true',
            'publish_lidar_tf': 'false',   # robot_state_publisher owns these
            'publish_imu_tf': 'false',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(trov_share, 'rviz', 'bringup.rviz')],
        parameters=[{'use_sim_time': False}],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(args + [
        robot_state_publisher,
        joint_state_publisher,
        sensor,
        odom_fastlio, odom_pointlio, odom_ekf, odom_ekf_pointlio,
        localizer,
        rviz,
    ])
