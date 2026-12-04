from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # map_node nie jest uruchamiany, bo /map dostarcza SLAM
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

    traj = Node(
        package='rover_control',
        executable='traj_node',
        name='traj_node',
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
        traj,
        map_to_world,
        serwo,
    ])
