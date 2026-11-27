from setuptools import setup

package_name = 'rover_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
         ['launch/bridge_launch.py', 'launch/closed_loop_bridge_launch.py']),
        ('share/' + package_name + '/config', ['config/bridge.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Akash Singh',
    maintainer_email='akashsingh1582003@gmail.com',
    description='Bridge between ROS2 cmd_vel and ESP32 rover via serial UART',
    license='MIT',
    entry_points={
        'console_scripts': [
            'cmd_vel_bridge = rover_bridge.cmd_vel_bridge:main',
            'closed_loop_bridge = rover_bridge.closed_loop_bridge:main',
            'drive_monitor = rover_bridge.drive_monitor:main',
            'odom_guard = rover_bridge.odom_guard:main',
        ],
    },
)
