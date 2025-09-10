
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import PoseStamped
from rclpy.task import Future
from action_msgs.msg import GoalStatus

import math
import rclpy

class NavClient(Node):
    def __init__(self,namespace= ""):
        super().__init__('nav_client')
        self._ac = ActionClient(self, NavigateToPose, f'{namespace}/navigate_to_pose')

    def send_goal_async(self, x, y, oriantation):
        self._done = False  
        self._ac.wait_for_server()
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation = oriantation
        goal.pose = p
        self.get_logger().info(f"Goal x: {x:.2f} y: {y:.2f}")
        
        send_goal_future = self._ac.send_goal_async(goal, feedback_callback=self._feedback_cb)
        send_goal_future.add_done_callback(self._goal_response_callback)

            
    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            self._done = True
            return
        self.get_logger().info('Goal accepted')
        self._result_future = goal_handle.get_result_async()
        self._result_future.add_done_callback(self._result_callback)

    def _feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(f'[Feedback] Distance Remaining = {fb.distance_remaining:.2f}')

    def _result_callback(self, future: Future):
        try:
            wrapped_result = future.result()  # <--- bu aslında "WrappedResult"
            result_msg = wrapped_result.result  # NavigateToPose.Result tipinde
            status = wrapped_result.status     # GoalStatus enum
            
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info("Goal succeesfully completed!")
            elif status == GoalStatus.STATUS_ABORTED:
                self.get_logger().warn("Goal aborted! (plan bulunamadı ya da hata oluştu)")
            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().info("Goal canceled!")
            else:
                self.get_logger().info(f"Goal status: {status}")
                
            self._done = True
        except Exception as e:
            self.get_logger().error(f'Error in result callback: {e}')
            self._done = True

    def send_goal_sync(self, x, y, orientation):
        self._ac.wait_for_server()

        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation = orientation
        goal.pose = p

        # Goal gönder
        self.get_logger().info(f"Goal sending: ({x:.2f}, {y:.2f})")
        send_goal_future = self._ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected")
            return None

        self.get_logger().info("Goal accepted")

        # Sonucu bekle
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()

        status = wrapped_result.status
        result_msg = wrapped_result.result  # bu SUCCEEDED olursa dolu, yoksa None olabilir

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Goal completed successfully!")
            return True 

        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn("Goal aborted! Could not reach target.")
            return None

        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn("Goal was canceled by client or server.")
            return None

        else:
            self.get_logger().warn(f"Goal failed with unknown status={status}")
            return None

class NavPathPlanner(Node):
    def __init__(self,namespace=""):
        super().__init__('path_planner')
        self._ac = ActionClient(self, ComputePathToPose,f'{namespace}/compute_path_to_pose')
        # self._ac = ActionClient(self, ComputePathToPose,'/compute_path_to_pose')
        self.get_logger().info("Waiting for ComputePathToPose action server...")
        self._ac.wait_for_server()
        self.get_logger().info("Action server available.")

        self._done = False

    def compute_path(self, start: tuple, goal: tuple):
        self._done = False
        goal_msg = ComputePathToPose.Goal()

        # Start
        goal_msg.start = PoseStamped()
        goal_msg.start.header.frame_id = 'map'
        goal_msg.start.pose.position.x = float(start[0])
        goal_msg.start.pose.position.y = float(start[1])
        goal_msg.start.pose.orientation.w = 1.0

        # Goal
        goal_msg.goal = PoseStamped()
        goal_msg.goal.header.frame_id = 'map'
        goal_msg.goal.pose.position.x = float(goal[0])
        goal_msg.goal.pose.position.y = float(goal[1])
        goal_msg.goal.pose.orientation.w = 1.0

        # Goal gönder
        send_future = self._ac.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected by planner")
            return None, 0.0

        # Sonucu bekle
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped_result = result_future.result()
        path_msg = wrapped_result.result.path

        # Path ve distance hesapla
        path = path_msg.poses
        distance = 0.0
        for i in range(1, len(path)):
            x1, y1 = path[i-1].pose.position.x, path[i-1].pose.position.y
            x2, y2 = path[i].pose.position.x, path[i].pose.position.y
            distance += math.hypot(x2 - x1, y2 - y1)

        return path, distance

    def _goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Goal rejected by planner")
            self._done = True
            return

        self.get_logger().info("Goal accepted by planner")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_callback)

    def _result_callback(self, future):
        try:
            wrapped_result = future.result()
            path_msg = wrapped_result.result.path  # nav_msgs/Path
            self._path = path_msg.poses

            # Distance hesaplama
            length = 0.0
            for i in range(1, len(self._path)):
                x1, y1 = self._path[i-1].pose.position.x, self._path[i-1].pose.position.y
                x2, y2 = self._path[i].pose.position.x, self._path[i].pose.position.y
                length += math.hypot(x2 - x1, y2 - y1)
            
            self._distance = length

            self.get_logger().info(f"Planned path with {len(self._path)} poses. Total distance: {length:.2f} m")
            self._done = True

        except Exception as e:
            self.get_logger().error(f"Error in result callback: {e}")
            self._done = True
