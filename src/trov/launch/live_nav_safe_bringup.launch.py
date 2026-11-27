# =============================================================================
# live_nav_safe_bringup.launch.py  --  live_nav_bringup PLUS a collision monitor
# =============================================================================
# This is a drop-in alternative to live_nav_bringup.launch.py. It brings up the
# whole 507 ULV exactly the same way, and additionally wires a Nav2 collision
# monitor into the drive path so an obstacle in the stop zone halts the vehicle.
#
#   ros2 launch trov live_nav_safe_bringup.launch.py                 # front zones
#   ros2 launch trov live_nav_safe_bringup.launch.py zones:=all      # all round
#
# IT DOES NOT MODIFY ANY EXISTING FILE. It includes the same two launch files
# live_nav_bringup already uses, and adds three things of its own:
#
#   1. A remap so the bridge reads /cmd_vel_safe (the monitor's filtered output)
#      instead of the raw /cmd_vel. Command path becomes:
#         controller --/cmd_vel--> collision_monitor_507 --/cmd_vel_safe--> bridge
#
#   2. Its own monitor node, collision_monitor_507, configured from
#      config/collision_monitor_507.yaml (Nav2 Humble parameter names). The
#      collision_monitor node that navigation.launch.py starts is left alone and
#      never activated, so it stays idle (no subscriptions, no publishers).
#
#   3. A small dedicated lifecycle manager that ACTIVATES collision_monitor_507.
#
# If collision_monitor_507 fails to activate, /cmd_vel_safe carries nothing and
# the bridge gets no commands: autonomous driving stops working (fails safe).
# Check after start-up:  ros2 lifecycle get /collision_monitor_507  -> active
#
# TO GO BACK: just run live_nav_bringup.launch.py instead.
#
# Start with the vehicle still, DISARMED, parked at the saved start spot (or send
# the pose in RViz). Nav2 only moves the vehicle in AUTO + ARMED, after a goal.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetLaunchConfiguration, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

MONITOR_NAME = 'collision_monitor_507'

# zones:=<key>  ->  polygons the monitor uses (defined in collision_monitor_507.yaml)
ZONE_SETS = {
    'front': ['PolygonStop', 'PolygonSlow'],
    'all': ['PolygonStopAll', 'PolygonSlowAll'],
}


def _check_args(context):
    """Refuse argument combinations this launch file cannot wire correctly."""
    # ekf_odometry.launch.py (odom_source:=ekf) has its own 'params_file' argument.
    # We set the launch configuration 'params_file' for the bridge, so with that
    # odometry source the EKF would be given the bridge settings file.
    if LaunchConfiguration('odom_source').perform(context) == 'ekf':
        raise RuntimeError(
            "odom_source:='ekf' is not supported by live_nav_safe_bringup: its EKF launch has a "
            "'params_file' argument that would receive the bridge settings. Use ekf_pointlio "
            "(default), fastlio or pointlio, or use live_nav_bringup.launch.py.")
    return []


def _collision_monitor(context, monitor_params):
    """Start the monitor with the polygon set chosen by zones:=front|all."""
    zones = LaunchConfiguration('zones').perform(context)
    if zones not in ZONE_SETS:
        raise RuntimeError(f"zones:='{zones}' is not valid, use one of {list(ZONE_SETS)}")

    actions = []
    if zones == 'front':
        actions.append(LogInfo(msg=(
            '[507 SAFETY] WARNING: collision monitor zones=front. Only the area AHEAD '
            'of the bumper is protected. Sides and REAR are NOT protected (the delivery '
            'runner reverses on the way back). Use zones:=all for missions.')))
    else:
        actions.append(LogInfo(msg='[507 SAFETY] collision monitor zones=all (all round).'))

    actions.append(Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name=MONITOR_NAME,
        output='screen',
        # The dict comes after the file, so it wins: it picks the polygon set.
        parameters=[monitor_params,
                    {'use_sim_time': False, 'polygons': ZONE_SETS[zones]}],
    ))
    return actions


def generate_launch_description():
    trov_share = get_package_share_directory('trov')
    trov_launch = os.path.join(trov_share, 'launch')
    monitor_params = os.path.join(trov_share, 'config', 'collision_monitor_507.yaml')

    args = [
        DeclareLaunchArgument('map_path',
                              default_value=os.path.expanduser('~/ulv_ws/map2.pcd')),
        DeclareLaunchArgument('odom_source', default_value='ekf_pointlio'),
        DeclareLaunchArgument('imu_port', default_value='/dev/ttyIMU'),
        DeclareLaunchArgument('nav_delay', default_value='20.0',
                              description='seconds to wait before starting Nav2'),
        DeclareLaunchArgument('zones', default_value='front',
                              description='collision monitor zones: front (ahead of the '
                                          'bumper only, for testing) | all (all round)'),
        # Bridge settings file. Default is OUR copy (config/bridge_507.yaml), where
        # the stick-slip tuning experiments are made. Pass the path of
        # rover_bridge's own config/bridge.yaml to run with the original settings.
        DeclareLaunchArgument('bridge_params',
                              default_value=os.path.join(trov_share, 'config', 'bridge_507.yaml'),
                              description='settings file for closed_loop_bridge'),
    ]

    # --- Localization + bridge, with the bridge re-pointed at the safe topic ---
    # SetRemap applies to every node started later in THIS scoped group. Inside
    # live_localization_test only the closed_loop_bridge subscribes to /cmd_vel,
    # so the remap moves just the bridge onto /cmd_vel_safe and leaves the IMU,
    # lidar, odometry, localizer and guard untouched. scoped=True keeps the remap
    # from leaking into the Nav2 group below (the controller must keep publishing
    # the plain /cmd_vel that the monitor reads).
    #
    # closed_loop_bridge_launch.py has a 'params_file' argument (default: its own
    # bridge.yaml). live_localization_test does not set it, so setting that launch
    # configuration here, inside this scoped group, makes the bridge load our file
    # instead. Nothing else in this group uses an argument called params_file.
    # Check after start-up: the closed_loop_bridge process shows
    #   --params-file .../trov/config/bridge_507.yaml
    localization = GroupAction([
        SetRemap('/cmd_vel', '/cmd_vel_safe'),
        SetLaunchConfiguration('params_file', LaunchConfiguration('bridge_params')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(trov_launch, 'live_localization_test.launch.py')),
            launch_arguments={
                'map_path': LaunchConfiguration('map_path'),
                'odom_source': LaunchConfiguration('odom_source'),
                'imu_port': LaunchConfiguration('imu_port'),
            }.items(),
        ),
    ], scoped=True)

    # --- Nav2 (unchanged) -----------------------------------------------------
    # navigation.launch.py also starts a node called collision_monitor. Nothing
    # activates it (its lifecycle manager leaves it out, and ours manages only
    # collision_monitor_507), so it never subscribes or publishes anything.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(trov_launch, 'navigation.launch.py')))

    # --- Activate our collision monitor --------------------------------------
    # A lifecycle manager does not start a node; it transitions an already
    # running one to active. This one owns only collision_monitor_507.
    # bond_timeout is generous for the busy NX, matching navigation.launch.py.
    safety_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_safety',
        output='screen',
        parameters=[{'autostart': True},
                    {'node_names': [MONITOR_NAME]},
                    {'use_sim_time': False},
                    {'bond_timeout': 20.0}],
    )

    # Nav2, our monitor and the safety manager start after nav_delay, once
    # localization and the lidar are up. The lifecycle manager waits for the
    # monitor's services before configuring it, so starting them together is safe.
    return LaunchDescription(args + [
        OpaqueFunction(function=_check_args),
        localization,
        TimerAction(period=LaunchConfiguration('nav_delay'), actions=[
            GroupAction([navigation], scoped=True),
            OpaqueFunction(function=_collision_monitor, args=[monitor_params]),
            safety_manager,
        ]),
    ])
