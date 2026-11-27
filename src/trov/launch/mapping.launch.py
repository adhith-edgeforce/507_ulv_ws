# =============================================================================
# mapping.launch.py  --  build a map with lidar_slam_ros2 (LIDAR SLAM)
# =============================================================================
#   MID360S bringup (driver CustomMsg + relay + frames)
#   + scan_matcher        (pkg scanmatcher)       : /input_cloud -> front-end
#   + graph_based_slam    (pkg graph_based_slam)  : loop closure back-end
#
# The relay's /livox/points is remapped onto the scan matcher's /input_cloud.
# The scan matcher owns map -> odom -> base_link while mapping.
#
# Drive the robot to build the map, then save it:
#     ros2 service call /map_save std_srvs/srv/Empty
# This writes 'map.pcd' into the directory you launched from. Move/rename it
# into trov/maps/ and pass it to localization.launch.py via map_path:=...
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('trov')
    default_params = os.path.join(pkg_share, 'config', 'lidarslam_mapping.yaml') #_mapping  _indoor.
    # RViz config shipped with lidarslam: shows /map, /modified_map, /path and
    # /modified_path in the 'map' frame -- exactly this SLAM pipeline's output.
    default_rviz = os.path.join(
        get_package_share_directory('lidarslam'), 'rviz', 'mapping.rviz')

    params_file = LaunchConfiguration('params_file')
    cloud_topic = LaunchConfiguration('cloud_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    launch_sensor = LaunchConfiguration('launch_sensor')
    use_rviz = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    use_gdb = LaunchConfiguration('gdb')
    point_cloud = LaunchConfiguration('point_cloud')
    publish_map_odom = LaunchConfiguration('publish_map_odom')
    use_sim_time = LaunchConfiguration('use_sim_time')
    # Both SLAM nodes must share one clock, so this overrides the params file.
    node_clock = {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}

    # 'point_cloud' is an alias for 'cloud_topic': if given, it wins.
    cloud_input = PythonExpression([
        "'", point_cloud, "' if '", point_cloud, "' else '", cloud_topic, "'"])

    # Debug aid: wrap graph_based_slam in gdb (batch) so an uncaught-exception
    # crash prints a backtrace to this launch's output, then the node exits (it
    # is not 'required', so the rest of the pipeline keeps running). launch
    # splits `prefix` on whitespace and drops quotes, so every token here must be
    # a single word -- no multi-word `-ex` commands. `-batch` already disables
    # pagination/confirmation, and `-ex run -ex bt` runs then backtraces on abort.
    gdb_prefix = "gdb -batch -nx -ex run -ex bt --args"

    args = [
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='lidar_slam mapping params (scan_matcher + graph_based_slam)'),
        DeclareLaunchArgument('cloud_topic', default_value='/livox/points',
                              description='PointCloud2 input (relay output)'),
        DeclareLaunchArgument('point_cloud', default_value='',
                              description='alias for cloud_topic (overrides it when set)'),
        DeclareLaunchArgument('imu_topic', default_value='/livox/imu',
                              description='Imu topic for scan_matcher de-skew (used only when params use_imu:true)'),
        DeclareLaunchArgument('publish_map_odom', default_value='true',
                              description='publish placeholder identity map->odom static TF '
                                          '(needed while scan_matcher publish_tf:false)'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='use /clock (sim). Set false on the real robot'),
        DeclareLaunchArgument('launch_sensor', default_value='true',
                              description='bring up the MID360S driver+relay+TFs'),
        DeclareLaunchArgument('rviz', default_value='true',
                              description='open RViz to watch the map being built'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='RViz config file'),
        DeclareLaunchArgument('gdb', default_value='false',
                              description='wrap graph_based_slam in gdb (batch) to capture a crash backtrace'),
    ]

    sensor = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'livox_mid360.launch.py')),
        condition=IfCondition(launch_sensor),
    )

    scan_matcher = Node(
        package='scanmatcher',
        executable='scanmatcher_node',
        name='scan_matcher',
        output='screen',
        parameters=[params_file, node_clock],
        remappings=[('/input_cloud', cloud_input), ('imu', imu_topic)],
    )

    # Normal back end (default).
    graph_based_slam = Node(
        package='graph_based_slam',
        executable='graph_based_slam_node',
        name='graph_based_slam',
        output='screen',
        parameters=[params_file, node_clock],
        condition=UnlessCondition(use_gdb),
    )

    # Same back end, wrapped in gdb (only when gdb:=true) to capture a backtrace.
    graph_based_slam_gdb = Node(
        package='graph_based_slam',
        executable='graph_based_slam_node',
        name='graph_based_slam',
        output='screen',
        parameters=[params_file, node_clock],
        prefix=gdb_prefix,
        condition=IfCondition(use_gdb),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(use_rviz),
    )

    # PLACEHOLDER map->odom (identity). scan_matcher runs with publish_tf:false
    # (wheel odom owns odom->base_link), so something must connect map to odom.
    # Identity means the robot model in RViz follows raw wheel odom; the SLAM
    # pose is on /current_pose and /path, and /map is correct in the map frame.
    # Proper fix later: compute map->odom = slam_pose * inverse(odom_pose).
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_tf',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        condition=IfCondition(publish_map_odom),
    )

    return LaunchDescription(
        args + [sensor, map_to_odom, scan_matcher, graph_based_slam, graph_based_slam_gdb, rviz])
