import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
import os

def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'maze_world.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
def generate_launch_description():
    cfg = load_config()
    map_path = cfg['map_path']

    return LaunchDescription([
        ExecuteProcess(
            cmd=['gz', 'sim', map_path],
            output='screen'
        )
        
    ])
