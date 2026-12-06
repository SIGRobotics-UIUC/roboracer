"""Follow the gap, the no-map fallback (reactive /scan -> /drive, no localization or raceline):

    ros2 launch control follow_the_gap.launch.py [speed:=1.0]                          # the car: hold RB to drive
    ros2 launch control follow_the_gap.launch.py require_deadman:=false [speed:=1.0]   # the sim (alias ftg)

Needs only the bridge (or the car's drivers). Stop it with Ctrl-C before running race.sh: both publish /drive.
On the car /drive goes straight to the motors, so the node drives only while the joystick's deadman button
(deadman_button, default 5: RB on a Logitech F710) is held on a /joy message under 0.5 s old; otherwise it
publishes speed 0 with the steering it would use. Never pass require_deadman:=false on the car.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        SetParameter(name='use_sim_time', value=ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)),
        DeclareLaunchArgument('speed', default_value='1.0', description='drive speed [m/s]'),
        DeclareLaunchArgument('require_deadman', default_value='true',
                              description='drive only while the /joy deadman button is held; false only in the sim'),
        DeclareLaunchArgument('deadman_button', default_value='5', description='/joy button index (5: F710 RB)'),
        Node(
            package='control',
            executable='follow_the_gap_node',
            output='screen',
            parameters=[PathJoinSubstitution([FindPackageShare('control'), 'config', 'vehicle.yaml']), {
                'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                'require_deadman': ParameterValue(LaunchConfiguration('require_deadman'), value_type=bool),
                'deadman_button': ParameterValue(LaunchConfiguration('deadman_button'), value_type=int),
            }],
        ),
    ])
