from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gate = LaunchConfiguration('localization_gate')
    return LaunchDescription([
        DeclareLaunchArgument('localization_gate', default_value='false'),
        Node(
            package='communication', executable='localization_velocity_gate.py',
            name='localization_velocity_gate', output='screen', condition=IfCondition(gate),
        ),
        Node(
            package='communication', executable='communication',
            name='communication_sentry', output='screen', respawn=True,
            parameters=[{
                'communication.enable_performance_diagnostics': False,
                'communication.localization_gate': ParameterValue(gate, value_type=bool),
            }],
        ),
    ])
