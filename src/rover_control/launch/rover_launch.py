import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # map_node nie jest uruchamiany, bo /map dostarcza SLAM
    # sim:=true  -> symulacja (zegar /clock z Gazebo, TF map -> world)
    # sim:=false -> robot (zegar systemowy, serwa st3215, TF z RTAB-Map)
    sim = LaunchConfiguration('sim')
    use_sim_time = ParameterValue(sim, value_type=bool)

    config = os.path.join(get_package_share_directory('rover_control'), 'config', 'parameters.yaml')

    # Podmienia use_sim_time w całym yaml (planner_server i global_costmap)
    nav2_params = RewrittenYaml(
        source_file=os.path.join(
            get_package_share_directory('rover_control'), 'config', 'nav2_planner.yaml'),
        param_rewrites={'use_sim_time': sim},
        convert_types=True,
    )

    sterowanie = Node(
        package='rover_control',
        executable='sterowanie_node',
        name='sterowanie_node',
        output='screen',
        parameters=[config, {'use_sim_time': use_sim_time}],
    )

    mpc = Node(
        package='rover_control',
        executable='mpc_node',
        name='mpc_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    # Planer A* zastąpiony przez Nav2 (planner_server + nav2_path_node)
    # traj = Node(
    #     package='rover_control',
    #     executable='traj_node',
    #     name='traj_node',
    #     output='screen',
    # )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[nav2_params],
    )

    # Start z opóźnieniem: planer musi najpierw dostać /clock, inaczej limit czekania na TF
    # liczy się od czasu 0 i od razu jest przekroczony
    lifecycle_manager = TimerAction(period=3.0, actions=[Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_planner',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['planner_server'],
        }],
    )])

    nav2_path = Node(
        package='rover_control',
        executable='nav2_path_node',
        name='nav2_path_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    serwo = Node(
        package='st3215',
        executable='dane_node',
        name='dane_node',
        output='screen',
        parameters=[config],
        condition=UnlessCondition(sim),
    )

    map_to_world = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_world_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'world'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(sim),
    )

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='true'),
        sterowanie,
        mpc,
        # traj,
        planner_server,
        lifecycle_manager,
        nav2_path,
        map_to_world,
        serwo,
    ])
