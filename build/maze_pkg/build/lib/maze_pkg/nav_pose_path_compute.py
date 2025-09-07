# compute_path_client.py
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped

import yaml
from ament_index_python.packages import get_package_share_directory
import os


def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'tb3_maze_world.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
class PathClient(Node):
    def __init__(self):
        super().__init__('path_client')
        self.config = load_config()
        
        self._ac = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def send_goal(self, x, y, yaw=0.0):
        self._ac.wait_for_server()
        goal = ComputePathToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = self.config['navigation']['goal_x']
        pose.pose.position.y = self.config['navigation']['goal_y']
        # orientation as quaternion (z,w) for yaw=0:
        pose.pose.orientation.w = 1.0
        goal.goal = pose
        future = self._ac.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        self.get_logger().info(f"Goal x: {self.config['navigation']['goal_x']} y: {self.config['navigation']['goal_y']}")
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            rclpy.shutdown()
            return
        self.get_logger().info('Goal accepted, waiting result...')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._get_result_callback)

    def _get_result_callback(self, future):
        result = future.result().result
        path = result.path
        self.get_logger().info(f'Path received with {len(path.poses)} poses')
        rclpy.shutdown()

def main():
    rclpy.init()
    node = PathClient()
    node.send_goal(1.0, 0.0)
    rclpy.spin(node)
