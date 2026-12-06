"""ros2 launch perception mapping.launch.py track:=<name>

Cartographer mapping on /scan + /odom: TF map -> odom, /tracked_pose, /map (occupancy grid).
[imu:=true] imu:=false maps without the IMU (a car whose IMU is not at the rear axle).
Drive the lap(s) with teleop_keyboard, then save with: ros2 run perception save_map <name>
map_origin records the map origin in the sim world for map_to_world.yaml (does nothing on the car).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def cartographer_node(context):
    use_imu = LaunchConfiguration('imu').perform(context).lower() in ('true', '1')
    return [Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
                 output='screen',
                 arguments=['-configuration_directory', PathJoinSubstitution([FindPackageShare('perception'), 'config']),
                            '-configuration_basename', 'mapping.lua' if use_imu else 'mapping_no_imu.lua'],
                 remappings=[('imu', '/sensors/imu/raw')])]


def generate_launch_description():
    grid = Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
                name='cartographer_occupancy_grid_node', output='screen',
                arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'])

    map_origin = Node(package='perception', executable='map_origin', name='map_origin', output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        SetParameter(name='use_sim_time', value=ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)),
        DeclareLaunchArgument('track', description='track name; save with: ros2 run perception save_map <track>'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='use /sensors/imu/raw (needs the IMU at the origin of base_link); false: mapping_no_imu.lua'),
        LogInfo(msg=['Mapping track "', LaunchConfiguration('track'),
                     '". When done: ros2 run perception save_map ', LaunchConfiguration('track')]),
        OpaqueFunction(function=cartographer_node),
        grid,
        map_origin,
    ])
