from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import OpaqueFunction

def launch_metric_nodes(context, *args, **kwargs):
    count = int(context.launch_configurations["robot_count"])
    prefix = context.launch_configurations["namespace_prefix"]
    nodes = []
    for i in range(1, count+1):
        ns = f"{prefix}{i}"
        nodes.append(
            Node(
                package="maze_pkg",
                executable="metric_calculator",
                namespace=ns,
                name="explorer",
                parameters=[{"save_path":"/home/enes/Desktop/out1"}]
            )
        )
    return nodes
        
def generate_launch_description():
    # Declarations
    
    robot_count_arg = DeclareLaunchArgument("robot_count",
                            default_value="3")
    namespace_prefix_arg = DeclareLaunchArgument("namespace_prefix",
                            default_value="robot")
    robot_count = LaunchConfiguration("robot_count")
    namespace_prefix = LaunchConfiguration("namespace_prefix")
    
    # Actions
    ld = LaunchDescription()
    ld.add_action(robot_count_arg)
    ld.add_action(namespace_prefix_arg)
    ld.add_action(OpaqueFunction(function=launch_metric_nodes))

    return ld