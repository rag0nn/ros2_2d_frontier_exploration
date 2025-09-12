#!/usr/bin/env python3
import random

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'tb3_maze_world.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
def generate_launch_description():
    config = load_config()
    maze_world_path = config['map_path']
    x_choise = random.choice(config['spawn_x'])
    y_choise = random.choice(config['spawn_y'])

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    x_pose = LaunchConfiguration('x_pose', default=f'{x_choise}')
    y_pose = LaunchConfiguration('y_pose', default=f'{y_choise}')
    z_pose = LaunchConfiguration('z_pose', default='0.5')

    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    turtlebot3_gazebo_dir = get_package_share_directory('turtlebot3_gazebo')
    maze_dir = get_package_share_directory('maze_pkg')
    spawn_tb3_path = os.path.join(maze_dir, 'launch', 'spawn_tb3.launch.py')

    # Maze world
    start_maze_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r -v4 {maze_world_path}'
        }.items()
    )

    # TurtleBot3 spawn
    spawn_tb3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(spawn_tb3_path),
        launch_arguments={
            'x_pose': x_pose,
            'y_pose': y_pose,
            'z_pose': z_pose,
            'use_sim_time': use_sim_time
        }.items()
    )

    # Robot state publisher
    robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_gazebo_dir, 'launch', 'robot_state_publisher.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items()
    )

    # ros_gz_bridge node
    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        output='screen'
    )

    print(f"Robot will spawn at {x_choise} {y_choise}")
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        start_maze_world,
        spawn_tb3,
        robot_state_publisher_cmd,
        bridge_node
    ])
