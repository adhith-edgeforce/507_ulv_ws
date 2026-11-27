import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('rover_bridge'), 'config', 'bridge.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        # Set false with odom_source ekf or ekf_pointlio, where the EKF owns the TF.
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument('control_mode', default_value='closed_loop'),
        DeclareLaunchArgument('feedback_source', default_value='raw'),
        Node(
            package='rover_bridge',
            executable='closed_loop_bridge',
            name='closed_loop_bridge',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'publish_tf': ParameterValue(
                        LaunchConfiguration('publish_tf'), value_type=bool),
                    'control_mode': LaunchConfiguration('control_mode'),
                    'feedback_source': LaunchConfiguration('feedback_source'),
                },
            ],
        ),
    ])
