import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim = LaunchConfiguration('sim')
    use_sim_time = ParameterValue(sim, value_type=bool)
    config = os.path.join(get_package_share_directory('rover_control'), 'config', 'parameters.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        Node(package='joy', executable='joy_node', name='joy_node'),
        Node(
            package='rover_control',
            executable='kontrola_node',   # nazwa z entry_points w setup.py
            name='kinematyka',            # musi być taka jak w exomy.yaml
            output='screen',
            parameters=[config, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='st3215',
            executable='dane_node',
            name='dane_node',
            output='screen',
            parameters=[config],
            condition=UnlessCondition(sim),
        ),
    ])