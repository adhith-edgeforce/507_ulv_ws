from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rover_bridge',
            executable='cmd_vel_bridge',
            name='cmd_vel_bridge',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyTHS1',
                'baud_rate': 115200,
                'max_speed': 1.0,
                'max_yaw_rate': 1.0,
                'timeout_ms': 500,
                'send_rate_hz': 20.0,
                'wheel_radius': 0.23,
                'wheel_base': 1.0,
                'ticks_per_rev': 2400,
            }],
        ),
    ])
