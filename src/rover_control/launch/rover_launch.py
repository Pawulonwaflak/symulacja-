import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    # map_node nie jest uruchamiany, bo /map dostarcza SLAM
    nav2_params = os.path.join(
        get_package_share_directory('rover_control'), 'config', 'nav2_planner.yaml')

    sterowanie = Node(
        package='rover_control',
        executable='sterowanie_node',
        name='sterowanie_node',
        output='screen',
    )

    mpc = Node(
        package='rover_control',
        executable='mpc_node',
        name='mpc_node',
        output='screen',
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
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['planner_server'],
        }],
    )])

    nav2_path = Node(
        package='rover_control',
        executable='nav2_path_node',
        name='nav2_path_node',
        output='screen',
    )

    serwo = Node(
        package='st3215',
        executable='dane_node',
        name='dane_node',
        output='screen',
    )

    map_to_world = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_world_tf',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'world'],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        sterowanie,
        mpc,
        # traj,
        planner_server,
        lifecycle_manager,
        nav2_path,
        map_to_world,
        serwo,
    ])
