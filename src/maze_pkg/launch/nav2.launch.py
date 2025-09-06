from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os

def generate_launch_description():
    params_file = '/home/enes/Desktop/ene_ws/src/maze_pkg/config/nav2_params.yaml'

    bringup_dir = '/opt/ros/jazzy/share/nav2_bringup/launch'
    rviz_launch_file = os.path.join(bringup_dir, 'rviz_launch.py')

    # SLAM Toolbox launch
    slam_toolbox_launch_file = '/opt/ros/jazzy/share/slam_toolbox/launch/online_async_launch.py'

    return LaunchDescription([

        # SLAM Toolbox launch include
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_toolbox_launch_file),
            launch_arguments={'use_sim_time': 'true'}.items()
        ),
        
        # Global Planner
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': True}]
        ),

        # Local Controller
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': True}]
        ),

        # Behavior Tree Navigator (hedefe gitmeyi yöneten)
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file, {'use_sim_time': True}]
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file, {'use_sim_time': True}]
        ),


        # Lifecycle Manager (hepsini active hale getirir)
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'planner_server',
                    'controller_server',
                    'bt_navigator',
                    'behavior_server'
                ]
            },]
        ),
        
        # cmd_vel to cmd_vel_stamped bridge node
        Node(
            package='maze_pkg',
            executable= 'twist_bridge_cmd_vel_stamped',
            name="cmd_vel_stamped_bridge",
            output="screen",
            parameters=[{
                'use_sim_time': True,
            }]
        ),
        
        # Nav2 RViz launch
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rviz_launch_file),
            launch_arguments={'use_sim_time': 'true'}.items()
        )

    ])
