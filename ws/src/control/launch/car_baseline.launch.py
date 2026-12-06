"""The car baseline: one launch file, the settings frozen (docs/car_baseline.md).

    ros2 launch control car_baseline.launch.py track:=<name> use_sim_time:=true            # AutoDRIVE
    ros2 launch control car_baseline.launch.py track:=<name>                               # the car (wall clock)
        [speed_scale:=0.5] [max_speed:=0.0] [particles:=1000]

MCL on tracks/<name>/map.yaml, pure pursuit with adaptive lookahead on the track's raceline, lap logger. No
avoidance, no overtaking, no slip monitor. Only the track, the speed and the clock can be set here; anything
else goes through race.launch.py, which this file includes.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# race.launch.py arguments fixed by the baseline (test_car_baseline_launch.py checks the names exist there)
FROZEN = {
    'localizer': 'mcl',
    'controller': 'pure_pursuit',
    'avoid': 'false',
    'segments': 'false',
    'adaptive_particles': 'false',
    'adaptive_lookahead': 'true',
    'slip_monitor': 'false',
    'log_laps': 'true',
}
# race.launch.py arguments passed through, with the baseline's defaults
OPEN = {
    'track': None,
    'speed_scale': '0.5',
    'max_speed': '0.0',
    'particles': '1000',
    'use_sim_time': 'false',
}


def generate_launch_description():
    declared = [DeclareLaunchArgument(name, default_value=default) if default is not None
                else DeclareLaunchArgument(name, description='track name under ws/tracks/')
                for name, default in OPEN.items()]
    arguments = {**FROZEN, **{name: LaunchConfiguration(name) for name in OPEN}}
    return LaunchDescription([
        *declared,
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('control'), 'launch', 'race.launch.py']),
            launch_arguments=arguments.items()),
    ])
