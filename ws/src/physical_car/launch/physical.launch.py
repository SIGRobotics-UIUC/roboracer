"""Isolated physical bringup + joystick mapping or gated racing; never simulator resets."""
import json
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from perception.tracks import track_dir
from physical_car.plan import digest
from physical_car.profile import validate_profile


def nodes(context):
    mode = LaunchConfiguration('mode').perform(context)
    localizer = LaunchConfiguration('localizer').perform(context)
    if mode not in ('bringup', 'mapping', 'race') or localizer not in ('cartographer', 'mcl'):
        raise ValueError('mode: bringup|mapping|race; localizer: cartographer|mcl')
    avoid = LaunchConfiguration('avoid').perform(context).lower() == 'true'
    profile = LaunchConfiguration('profile').perform(context)
    with open(profile) as f:
        params = yaml.safe_load(f)
    geometry = params['/**']['ros__parameters']
    validate_profile(params)
    share = get_package_share_directory('physical_car')
    def node(package, executable, name, **kwargs):
        overrides = kwargs.pop('parameters', [])
        return Node(package=package, executable=executable, name=name, output='screen',
                    parameters=[profile, *overrides, {'use_sim_time': False}], **kwargs)
    actuator_topics = [('commands/motor/speed', '/commands/motor/speed'),
                       ('commands/servo/position', '/commands/servo/position')]
    result = [node('physical_car', 'command_gate', 'physical_command_gate'),
              node('joy', 'joy_node', 'joy'),
              node('vesc_driver', 'vesc_driver_node', 'vesc_driver', remappings=actuator_topics),
              node('vesc_ackermann', 'ackermann_to_vesc_node', 'ackermann_to_vesc',
                   remappings=[('ackermann_cmd', '/ackermann_cmd'), *actuator_topics]),
              node('vesc_ackermann', 'vesc_to_odom_node', 'vesc_to_odom',
                   remappings=[('sensors/core', '/sensors/core'),
                               ('sensors/servo_position_command', '/sensors/servo_position_command'),
                               ('odom', '/odom')]),
              node('urg_node', 'urg_node_driver', 'urg_node'),
              node('tf2_ros', 'static_transform_publisher', 'laser_mount',
                   arguments=['--x', str(geometry['laser_x']), '--y', str(geometry['laser_y']),
                              '--z', str(geometry['laser_z']), '--roll', str(geometry['laser_roll']),
                              '--pitch', str(geometry['laser_pitch']), '--yaw', str(geometry['laser_yaw']), '--frame-id', 'base_link',
                              '--child-frame-id', 'laser'])]
    if mode != 'bringup':
        track = LaunchConfiguration('track').perform(context)
        if not track or os.path.basename(track) != track:
            raise ValueError('provide a simple track name')
        d = track_dir(track)
        if mode == 'mapping' and os.path.exists(d):
            raise ValueError('mapping requires a NEW track name; preserve existing artifacts')
        if mode == 'race':
            required = ['raceline.csv', 'map.yaml', 'physical_plan.json']
            if localizer == 'cartographer':
                required.append('map.pbstream')
            for name in required:
                if not os.path.isfile(os.path.join(d, name)):
                    raise ValueError(f'Missing {d}/{name}; use physical_car build_raceline after saving optimized poses')
            with open(os.path.join(d, 'physical_plan.json')) as f:
                receipt = json.load(f)
            if (receipt['raceline_sha256'] != digest(os.path.join(d, 'raceline.csv')) or
                    receipt['profile_sha256'] != digest(profile)):
                raise ValueError('physical planning receipt mismatch; rebuild with matching hardware profile')
        if mode == 'mapping' or localizer == 'cartographer':
            args = ['-configuration_directory', os.path.join(share, 'config'),
                    '-configuration_basename', 'mapping.lua' if mode == 'mapping' else 'localization.lua']
            if mode == 'race':
                args += ['-load_state_filename', os.path.join(d, 'map.pbstream'),
                         '-load_frozen_state', 'true', '-start_trajectory_with_default_topics=false']
            result += [node('cartographer_ros', 'cartographer_node', 'cartographer_node', arguments=args),
                       node('cartographer_ros', 'cartographer_occupancy_grid_node', 'occupancy_grid',
                            arguments=['-resolution', '0.05'])]
            if mode == 'race':
                result.append(node('physical_car', 'localization_gate', 'physical_localization_gate'))
        else:
            result.append(node('perception', 'mcl_node', 'mcl',
                               parameters=[os.path.join(get_package_share_directory('perception'), 'config', 'mcl.yaml'),
                                           {'track': track, 'hardware_mode': True}],
                               remappings=[('/autodrive/roboracer_1/sim_reset', '/physical/disabled_reset')]))
        if mode == 'race':
            result.append(node('control', 'pure_pursuit_node', 'pure_pursuit', parameters=[{
                'track': track, 'pose_topic': '/localized_pose',
                'speed_scale': 0.5, 'max_speed': geometry['speed_limit'], 'avoid': avoid}]))
            if avoid:
                result.append(node('planning', 'obstacle_spliner_node', 'obstacle_spliner', parameters=[{
                    'raceline_path': os.path.join(d, 'raceline.csv'), 'map_yaml': os.path.join(d, 'map.yaml'),
                    'pose_topic': '/localized_pose'}]))
    # A failed sensor/converter/localizer stops the complete stack, including repeated gate stops.
    handlers = [RegisterEventHandler(OnProcessExit(target_action=n,
                on_exit=[EmitEvent(event=Shutdown(reason='physical stack process exited'))])) for n in result]
    return handlers + result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('avoid', default_value='false'),
        DeclareLaunchArgument('mode', default_value='bringup'),
        DeclareLaunchArgument('track', default_value=''),
        DeclareLaunchArgument('localizer', default_value='cartographer'),
        DeclareLaunchArgument('profile', default_value=os.path.join(
            get_package_share_directory('physical_car'), 'config', 'reference.yaml')),
        OpaqueFunction(function=nodes)])
