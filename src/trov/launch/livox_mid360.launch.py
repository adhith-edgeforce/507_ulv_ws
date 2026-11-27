# =============================================================================
# livox_mid360.launch.py  --  MID360S sensor bringup (driver + relay + frames)
# =============================================================================
# Shared building block included by every odometry / mapping / localization
# launch. Brings up, in one place:
#
#   1. livox_ros_driver2  in CustomMsg mode  -> /livox/lidar (CustomMsg)
#                                               /livox/imu   (Imu)
#   2. livox_to_pointcloud2 relay            -> /livox/points (PointCloud2)
#      so both formats are on the bus continuously: CustomMsg for FAST-LIO /
#      Point-LIO, PointCloud2 for lidar_slam / lidar_localization.
#   3. a placeholder static TF for the sensor frame:
#         base_link -> lidar_link      (TODO: measure once the MID360S is mounted)
#
# Standard frame_id on the lidar is 'lidar_link' (overrides the Livox default
# 'livox_frame'), so the whole stack speaks one set of names.
#
# NOTE on IMUs: the MID360's INTERNAL IMU (/livox/imu) is used only by the LIO
# nodes, which handle the lidar<->IMU offset internally via extrinsic_T/R in
# their configs -- so the LIO stack treats its body frame as 'lidar_link' and
# we do NOT publish a separate MID360-IMU TF here. The 'imu_link' frame (URDF,
# on the chassis) belongs to the EXTERNAL hwt605 IMU used by the EKF.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('trov')
    default_cfg = os.path.join(pkg_share, 'config', 'MID360s_config.json')

    frame_id = LaunchConfiguration('frame_id')
    user_config_path = LaunchConfiguration('user_config_path')
    publish_pointcloud2 = LaunchConfiguration('publish_pointcloud2')
    publish_sensor_tf = LaunchConfiguration('publish_sensor_tf')

    args = [
        DeclareLaunchArgument('frame_id', default_value='lidar_link',
                              description='frame_id stamped on the lidar data'),
        DeclareLaunchArgument('user_config_path', default_value=default_cfg,
                              description='MID360S driver JSON (IP/port) config'),
        DeclareLaunchArgument('publish_pointcloud2', default_value='true',
                              description='run the CustomMsg->PointCloud2 relay'),
        DeclareLaunchArgument('publish_sensor_tf', default_value='true',
                              description='publish placeholder base_link->lidar_link->imu_link TFs'),
    ]

    # --- 1. Livox MID360S driver (CustomMsg mode) ---------------------------
    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[{
            'xfer_format': 1,                 # 1 = Livox CustomMsg (required by LIO)
            'multi_topic': 0,                 # all lidars share one topic
            'data_src': 0,                    # 0 = live lidar
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': frame_id,             # -> lidar_link
            'lvx_file_path': '/home/livox/livox_test.lvx',
            'user_config_path': user_config_path,
            'cmdline_input_bd_code': 'livox0000000001',
        }],
    )

    # --- 2. CustomMsg -> PointCloud2 relay -----------------------------------
    relay = Node(
        package='trov',
        executable='livox_to_pointcloud2',
        name='livox_to_pointcloud2',
        output='screen',
        condition=IfCondition(publish_pointcloud2),
        parameters=[{
            'input_topic': '/livox/lidar',
            'output_topic': '/livox/points',
            'frame_id': '',                   # keep the driver's frame (lidar_link)
        }],
    )

    # --- 3. Sensor-frame static TF (measured mount, 2026-11-02) --------------
    # base_link -> lidar_link. Keep in sync with lidar_joint in
    # description/trov.urdf.xacro (bringup.launch.py uses the URDF instead and
    # sets publish_sensor_tf:=false).
    #   sensor bottom 0.590 m above ground, 0.532 m forward of chassis centre,
    #   centred, pitched 25 deg DOWN (+0.4363 rad about Y), connector to the rear.
    #   lidar_link = measurement origin O, 47 mm above the sensor bottom along
    #   the tilted sensor Z -> (0.532+0.020, 0, 0.590+0.043).
    base_to_lidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_lidar_tf',
        output='screen',
        condition=IfCondition(publish_sensor_tf),
        arguments=[
            '--x', '0.552', '--y', '0.0', '--z', '0.633',
            '--roll', '0.0', '--pitch', '0.4363', '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'lidar_link',
        ],
    )

    # base_link -> imu_link for the external hwt605 IMU. Keep in sync with
    # imu_joint in the URDF (0.73 chassis height - 0.30). Without this frame the
    # EKF drops every IMU message when robot_state_publisher is not running.
    base_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu_tf',
        output='screen',
        condition=IfCondition(publish_sensor_tf),
        arguments=[
            '--x', '0.17', '--y', '0.0', '--z', '0.56',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'imu_link',
        ],
    )

    # lidar_link -> livox_frame for the MID360's INTERNAL IMU. /livox/imu is
    # stamped with the Livox driver default frame 'livox_frame' (the point-cloud
    # relay is forced to lidar_link, but the IMU keeps the driver frame), and
    # lidar_localization transforms IMU preintegration samples from that frame to
    # base_link. Without this TF the lookup fails every sample, so IMU
    # preintegration and continuous-time deskew never run (confirmed 2026-11-16:
    # imu_integrated_sample_count stuck at 0, deskew_ready false, thousands of
    # "Failed to transform IMU preintegration sample from livox_frame" warnings),
    # leaving the localizer on raw un-deskewed scans that mismatch during motion.
    # Offset is the official MID-360S IMU position in point-cloud (=lidar_link O)
    # coordinates from the Livox Mid-360S User Manual v1.0: x=11.0, y=23.29,
    # z=-44.12 mm, with the IMU axes aligned to the point-cloud axes (no rotation).
    lidar_to_livox_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_to_livox_imu_tf',
        output='screen',
        condition=IfCondition(publish_sensor_tf),
        arguments=[
            '--x', '0.011', '--y', '0.02329', '--z', '-0.04412',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'lidar_link',
            '--child-frame-id', 'livox_frame',
        ],
    )

    return LaunchDescription(args + [livox_driver, relay, base_to_lidar, base_to_imu,
                                     lidar_to_livox_imu])
