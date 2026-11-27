# =============================================================================
# ekf_pointlio_odometry.launch.py  --  EKF( Point-LIO + IMU + wheel )  [OPTION 4]
# =============================================================================
# Odometry OPTION 4 of 4 -- lidar-inertial pose fused with dead-reckoning.
#
#   MID360S bringup (driver CustomMsg + relay + frames)
#   + Point-LIO               : /livox/lidar + /livox/imu -> /aft_mapped_to_init
#   + lio_odom_bridge.py      : /aft_mapped_to_init -> /pointlio/odom
#                               (publish_tf:=FALSE -- the EKF owns the TF;
#                                injects a fixed pose covariance because
#                                Point-LIO publishes a zero covariance)
#   + robot_localization EKF  : fuses /pointlio/odom (X,Y,yaw)
#                                     + /wheel/odom   (Vx)
#                                     + imu/data      (yaw rate)
#                               -> /odometry/filtered  and  odom -> base_link
#
#   Output topic : /odometry/filtered   (nav_msgs/Odometry)
#   Output TF    : odom -> base_link     (owned by the EKF)
#
# ASSUMES the wheel + external-IMU drivers are already running (same convention
# as ekf_odometry.launch.py), i.e. the hardware bringup provides:
#     /wheel/odom   (rover_bridge  -- run it with publish_tf:=false!)
#     imu/data      (hwt605 driver, frame imu_link)
#     imu_link TF   (robot_state_publisher / URDF, or a static TF)
# Point-LIO's own camera_init->aft_mapped TF is a separate subtree and does not
# conflict with odom->base_link.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('trov')
    default_lio_cfg = os.path.join(pkg_share, 'config', 'point_lio_mid360.yaml')
    default_ekf_cfg = os.path.join(pkg_share, 'config', 'ekf_pointlio.yaml')

    lio_config = LaunchConfiguration('config_file')
    ekf_config = LaunchConfiguration('ekf_config_file')
    launch_sensor = LaunchConfiguration('launch_sensor')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    args = [
        DeclareLaunchArgument('config_file', default_value=default_lio_cfg,
                              description='Point-LIO MID360 config'),
        DeclareLaunchArgument('ekf_config_file', default_value=default_ekf_cfg,
                              description='robot_localization EKF config'),
        DeclareLaunchArgument('launch_sensor', default_value='true',
                              description='bring up the MID360S driver+relay+TFs'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true only when replaying a bag'),
    ]

    # --- MID360S sensor bringup (driver + relay + base_link->lidar_link TF) ---
    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'livox_mid360.launch.py')),
        condition=IfCondition(launch_sensor),
    )

    # --- Point-LIO (lidar-inertial pose) -------------------------------------
    point_lio = Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=[lio_config, {'use_sim_time': use_sim_time}],
    )

    # --- Bridge Point-LIO pose into an intermediate topic for the EKF --------
    # publish_tf:=false  -> the EKF owns odom->base_link, not the bridge.
    # pose_covariance_diagonal -> Point-LIO ships a ZERO covariance; inject a
    # sane one so the EKF weights it against the wheel + IMU instead of locking
    # onto it. Tune these (var in m^2 / rad^2) against real data.
    bridge = Node(
        package='trov',
        executable='lio_odom_bridge.py',
        name='pointlio_odom_bridge',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/aft_mapped_to_init',
            'output_topic': '/pointlio/odom',
            'lio_body_frame': 'lidar_link',   # MID360 internal IMU ~ lidar_link
            'base_frame': 'base_link',
            'odom_frame': 'odom',
            'publish_tf': False,              # EKF owns odom -> base_link
            'two_d_mode': True,
            'zero_origin': True,
            'pose_covariance_diagonal': [0.0025, 0.0025, 0.01,
                                         0.01, 0.01, 0.0025],
        }],
    )

    # --- The fusing EKF (owns odom -> base_link, publishes /odometry/filtered)-
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {'use_sim_time': use_sim_time}],
        remappings=[('odometry/filtered', '/odometry/filtered')],
    )

    return LaunchDescription(args + [sensor, point_lio, bridge, ekf])
