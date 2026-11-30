"""Start Gazebo Fortress with any world and ONE of two robots, selected by robot:=vehicle|drone.

  robot:=vehicle  (default)  Ackermann UGV "vehicle_blue" (URDF) + ackermann_controller.
  robot:=drone               sjtu_drone (Fortress port, SDF) spawned at the drone_* pose,
                             flown holonomically via /drone/cmd_vel (VelocityControl).

Only one robot is spawned per run; the bridge, robot_state_publisher and controller follow the
selection, so /cmd_vel routing differs:
  vehicle -> geometry_msgs/Twist on /cmd_vel        (ackermann_controller -> 4 steer + 4 wheel)
  drone   -> geometry_msgs/Twist on /drone/cmd_vel  (VelocityControl, linear x/y/z + yaw)

Drive it (second terminal):
  vehicle:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  drone:    ros2 run teleop_twist_keyboard teleop_twist_keyboard \
              --ros-args -r /cmd_vel:=/drone/cmd_vel

Usage:
  ros2 launch ackermann_bot_bringup sim.launch.py                       # vehicle_blue
  ros2 launch ackermann_bot_bringup sim.launch.py robot:=drone          # drone at WA1 centre
  ros2 launch ackermann_bot_bringup sim.launch.py robot:=drone drone_x:=.. drone_y:=.. drone_z:=..
  ros2 launch ackermann_bot_bringup sim.launch.py world:=/path/to/any_world.sdf

Any world works as long as it has the Physics, UserCommands, SceneBroadcaster, Sensors, Imu and
NavSat systems. The world name is read from the file.
"""
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            ExecuteProcess, OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def world_name_from_sdf(path):
    """The <world name=...> of an SDF file (the Gazebo service names depend on it)."""
    world = ET.parse(path).getroot().find('world')
    if world is None or not world.get('name'):
        raise RuntimeError(f'no <world name="..."> found in {path}')
    return world.get('name')


def spawn_command(world, robot_file, x, y, z, yaw, name):
    """bash command that calls /world/<world>/create until the world is up and accepts it."""
    qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    req = (f'sdf_filename: "{robot_file}", name: "{name}", '
           f'pose: {{position: {{x: {x}, y: {y}, z: {z}}}, '
           f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}}}')
    script = (
        # the first start can take minutes: Gazebo downloads remote models (Fuel) before serving
        'for i in $(seq 1 180); do '
        f"out=$(ign service -s /world/{world}/create "
        '--reqtype ignition.msgs.EntityFactory --reptype ignition.msgs.Boolean '
        f"--timeout 2000 --req '{req}' 2>/dev/null); "
        f'case "$out" in *true*) echo "{name} spawned in world {world}"; exit 0;; esac; '
        'sleep 2; done; '
        f'echo "spawning {name} into world {world} FAILED" >&2; exit 1'
    )
    return ['bash', '-c', script]


def _setup(context, *args, **kwargs):
    desc_share = get_package_share_directory('ackermann_bot_description')
    bringup_share = get_package_share_directory('ackermann_bot_bringup')

    world = LaunchConfiguration('world').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    model = LaunchConfiguration('model').perform(context).lower()
    use_rviz = LaunchConfiguration('rviz').perform(context).lower() == 'true'
    rviz_config = LaunchConfiguration('rviz_config').perform(context)

    if model not in ('vehicle', 'drone'):
        raise RuntimeError(f"model must be 'vehicle' or 'drone', got '{model}'")

    # pick the RViz config per model unless the user passed rviz_config explicitly
    if not rviz_config:
        rviz_config = os.path.join(
            bringup_share, 'rviz',
            'bringup_drone.rviz' if model == 'drone' else 'bringup.rviz')

    gz_cmd = ['ign', 'gazebo', '-r', '-v', '3'] + (['-s'] if headless else []) + [world]
    world_name = world_name_from_sdf(world)

    actions = [ExecuteProcess(cmd=gz_cmd, output='screen')]

    if model == 'vehicle':
        x, y, z, yaw = (float(LaunchConfiguration(k).perform(context)) for k in ('x', 'y', 'z', 'yaw'))
        rear_steering = LaunchConfiguration('rear_steering').perform(context).lower() == 'true'
        urdf_file = os.path.join(desc_share, 'urdf', 'ackermann_bot.urdf')
        bridge_cfg = os.path.join(bringup_share, 'config', 'bridge_vehicle.yaml')
        with open(urdf_file, 'r') as f:
            robot_description = f.read()

        actions += [
            ExecuteProcess(cmd=spawn_command(world_name, urdf_file, x, y, z, yaw, 'vehicle_blue'),
                           output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                 parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}], output='screen'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(robot_description, value_type=str),
                              'use_sim_time': True}], output='screen'),
            Node(package='ackermann_bot_control', executable='ackermann_controller',
                 name='ackermann_controller',
                 parameters=[{'rear_steering': rear_steering, 'use_sim_time': True,
                              'cmd_timeout': 0.0}], output='screen'),
        ]
    else:  # drone
        dx, dy, dz, dyaw = (float(LaunchConfiguration(k).perform(context))
                            for k in ('drone_x', 'drone_y', 'drone_z', 'drone_yaw'))
        sdf_file = os.path.join(desc_share, 'models', 'sjtu_drone', 'sjtu_drone.sdf')
        urdf_file = os.path.join(desc_share, 'urdf', 'sjtu_drone.urdf')
        bridge_cfg = os.path.join(bringup_share, 'config', 'bridge_drone.yaml')
        with open(urdf_file, 'r') as f:
            robot_description = f.read()

        actions += [
            ExecuteProcess(cmd=spawn_command(world_name, sdf_file, dx, dy, dz, dyaw, 'sjtu_drone'),
                           output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
                 parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}], output='screen'),
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 name='robot_state_publisher',
                 parameters=[{'robot_description': ParameterValue(robot_description, value_type=str),
                              'use_sim_time': True}], output='screen'),
        ]

    if use_rviz:
        actions.append(
            Node(package='rviz2', executable='rviz2', name='rviz2',
                 arguments=['-d', rviz_config],
                 parameters=[{'use_sim_time': True}], output='screen'))
    return actions


def generate_launch_description():
    desc_share = get_package_share_directory('ackermann_bot_description')
    bringup_share = get_package_share_directory('ackermann_bot_bringup')
    default_world = os.path.join(desc_share, 'worlds', 'custom_world.sdf')

    return LaunchDescription([
        # make model://sjtu_drone/... resolve (mesh lives in <desc>/models/sjtu_drone)
        AppendEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.path.join(desc_share, 'models')),

        DeclareLaunchArgument('model', default_value='vehicle',
                              description="which model to spawn: 'vehicle' or 'drone'"),
        DeclareLaunchArgument('world', default_value=default_world, description='Path to the world SDF'),
        DeclareLaunchArgument('headless', default_value='false', description='true = server only (no GUI)'),
        DeclareLaunchArgument('rear_steering', default_value='false',
                              description='vehicle only: true = dual Ackermann'),
        DeclareLaunchArgument('rviz', default_value='true', description='start RViz'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='RViz config; empty = bringup.rviz (vehicle) / '
                                          'bringup_drone.rviz (drone)'),

        # vehicle_blue spawn pose (x east, y north, z up, yaw CCW [rad])
        DeclareLaunchArgument('x', default_value='60.6521'),
        DeclareLaunchArgument('y', default_value='57.7371'),
        DeclareLaunchArgument('z', default_value='0.2'),
        DeclareLaunchArgument('yaw', default_value='2.4190'),

        # drone spawn pose - SET drone_x / drone_y TO WAREHOUSE 1 CENTRE.
        # Defaults below are placeholders (vehicle_blue's area); z=1.5 starts it hovering.
        DeclareLaunchArgument('drone_x', default_value='55.7350'),
        DeclareLaunchArgument('drone_y', default_value='62.4635'),
        DeclareLaunchArgument('drone_z', default_value='1.75'),
        DeclareLaunchArgument('drone_yaw', default_value='-2.342'),

        OpaqueFunction(function=_setup),
    ])
