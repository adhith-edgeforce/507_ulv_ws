import os
from launch import LaunchDescription
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
  package_name = 'trov'
  pkg_share = get_package_share_directory(package_name)

  xacro_file_path = os.path.join(pkg_share, 'description', 'trov_shapes_indoor.urdf.xacro')
  world_file = os.path.join(pkg_share, "worlds", "warehouse_exterior.sdf")
  bridge_params = os.path.join(pkg_share, 'config', 'gz_bridge_indoor.yaml')
  icp_params      = os.path.join(pkg_share, 'config', 'icp_odometry.yaml')
  robot_description = Command(['xacro ', xacro_file_path])
  
  rviz_launch = LaunchConfiguration('rviz_launch', default='true') 

  rviz_node = Node(
    package='rviz2',
    executable='rviz2',
    name='rviz2',
    arguments=['-d', os.path.join(pkg_share, 'rviz', 'bringup.rviz')],
    output='screen',
    parameters=[{'use_sim_time': True}],
    condition=IfCondition(rviz_launch),
  )

  robot_state_publisher = Node(
    package='robot_state_publisher',
    executable='robot_state_publisher',
    name='robot_state_publisher',
    output='both',
    parameters=[{
      'robot_description': ParameterValue(robot_description, value_type=str),
      'use_sim_time': True
    }],
  )
  
  # Include the Gazebo launch file, provided by the ros_gz_sim package
  gazebo = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
                launch_arguments={'gz_args': ['-r -v4 ', world_file], 'on_exit_shutdown': 'true', 'use_sim_time': 'true'}.items()
  )

  # Run the spawner node from the ros_gz_sim package. The entity name doesn't really matter if you only have a single robot.
  spawn_entity = Node(package='ros_gz_sim', executable='create',
                      parameters=[{'use_sim_time': True}],
                      arguments=['-topic', 'robot_description',
                                  '-name', 'trov',
                                   '-x', '0.0', #'0',   
                                   '-y', '0.0', #'0', 
                                   '-z', '0.5', #'0',
                                   '-Y', '0.0'], # '3.12'],
                      output='screen'
  )

  pointcloud_to_laserscan = Node(
    package='pointcloud_to_laserscan',
    executable='pointcloud_to_laserscan_node',
    name='pointcloud_to_laserscan',
    parameters=[{
      'use_sim_time': True,
      #'target_frame': 'base_link',
      'transform_tolerance': 0.05,
      'min_height': 0.1,        # just above ground
      'max_height': 1.5,        # below top of robot
      'angle_min': -3.14159,
      'angle_max':  3.14159,
      'angle_increment': 0.00873,  # 1 degree resolution — was too fine before
      'scan_time': 0.067,          # match your LiDAR 15Hz = 0.067s
      'range_min': 0.5,
      'range_max': 15.0,
      'use_inf': True,
      'concurrency_level': 1,
    }],
    remappings=[('cloud_in', '/points'), ('scan', '/scan')],
  )

  ros_gz_bridge = Node(
    package='ros_gz_bridge',
    executable='parameter_bridge',
    name='parameter_bridge',
    parameters=[{'use_sim_time': True}],
    arguments=[
      '--ros-args',
      '-p',
      f'config_file:={bridge_params}',
    ],
    output='screen'
  )

  # ── icp_odometry ──────────────────────────────────────────────────────
    # Input:  /scan_cloud  (PointCloud2) ← remapped from /points
    #         /imu/data    (Imu)         ← used as motion guess between scans
    # Output: /odom        (Odometry)    + odom→base_link TF
    #
    # Key remappings:
    #   /points      → /scan_cloud   (icp_odometry's expected input topic)
    #   /imu/data    → /imu/data     (no change needed, shown for clarity)
  icp_odometry = Node(
      package='rtabmap_odom',
      executable='icp_odometry',
      name='icp_odometry',
      output='screen',
      parameters=[icp_params, {'use_sim_time': True}],
      remappings=[
          ('scan_cloud', '/points'),   # your gz_bridge publishes to /points
          ('imu',        '/imu/data'), # your gz_bridge publishes to /imu/data
          ('odom',       '/odom'),     # output goes to /odom → feeds EKF
      ],
      arguments=['--ros-args', '--log-level', 'icp_odometry:=WARN']
      # Uncomment to see verbose rtabmap logs (useful for debugging):
      # arguments=['--ros-args', '--log-level', 'debug']
  )

  return LaunchDescription([
    rviz_node,
    robot_state_publisher,
    gazebo,
    spawn_entity,
    #pointcloud_to_laserscan,
    ros_gz_bridge,
    #icp_odometry
  ])
