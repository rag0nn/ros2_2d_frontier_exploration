from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import OpaqueFunction

def launch_robots(context, *args, **kwargs):
    count = int(context.launch_configurations["robot_count"])
    prefix = context.launch_configurations["namespace_prefix"]
    nodes = []
    for i in range(1, count+1):
        ns = f"{prefix}{i}"
        nodes.append(
            Node(
                package="maze_pkg",
                executable="explorer",
                namespace=ns,
                name="explorer",
                parameters=[{"namespace":ns}]
            )
        )
    return nodes
        
def generate_launch_description():
    # Declarations
    
    robot_count_arg = DeclareLaunchArgument("robot_count",
                            default_value="2")
    namespace_prefix_arg = DeclareLaunchArgument("namespace_prefix",
                            default_value="robot")
    robot_count = LaunchConfiguration("robot_count")
    namespace_prefix = LaunchConfiguration("namespace_prefix")
    
    # Actions
    ld = LaunchDescription()
    ld.add_action(robot_count_arg)
    ld.add_action(namespace_prefix_arg)
    ld.add_action(OpaqueFunction(function=launch_robots))

    return ld