# navigate_client.py
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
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
    
class NavClient(Node):
    def __init__(self):
        super().__init__('nav_client')
        self.config = load_config()
        
        self._ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def send_goal(self, x, y):
        self._ac.wait_for_server()
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = self.config['navigation']['goal_x']
        p.pose.position.y = self.config['navigation']['goal_y']
        p.pose.orientation.w = 1.0
        goal.pose = p
        self.get_logger().info(f"Goal x: {self.config['navigation']['goal_x']} y: {self.config['navigation']['goal_y']}")
        
        send_goal_future = self._ac.send_goal_async(goal, feedback_callback=self._feedback_cb)
        send_goal_future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            rclpy.shutdown()
            return
        self.get_logger().info('Goal accepted')
        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(self._result_callback)

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(f'Feedback: distance_remaining={fb.distance_remaining:.2f}')

    def _result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Navigation result: {result.result} -- distance_remaining {result.distance_remaining}')
        rclpy.shutdown()

def main():
    rclpy.init()
    client = NavClient()
    client.send_goal(0.0, 0.0)
    rclpy.spin(client)
