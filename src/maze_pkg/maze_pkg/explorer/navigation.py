
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import PoseStamped
from rclpy.task import Future
from action_msgs.msg import GoalStatus

import math
import rclpy


class NavigationClient(Node):
    
    def __init__(self,callback_group):
        super().__init__('nav_client')
        
        # initializastion
        self.ac_navigate = ActionClient(self, NavigateToPose, f'navigate_to_pose', callback_group=callback_group)
        self.ac_compute_path = ActionClient(self, ComputePathToPose,f'compute_path_to_pose', callback_group=callback_group)
        
        # checks
        self.get_logger().info(f"Waiting for NavigateToPose action server... (navigate_to_pose)")
        self.ac_navigate.wait_for_server()
        self.get_logger().info("NavigateToPose server available.")
        
        self.get_logger().info(f"Waiting for ComputePathToPose action server... (compute_path_to_pose)")
        self.ac_compute_path.wait_for_server()
        self.get_logger().info("ComputePathToPose server available.")
        
        # variables
        self._done = True
        self._last_feedback_log_time = 0.0
        self._last_nav_start = None
        self._last_nav_goal = None
        
    def compute_path(self, start: tuple, goal: tuple):
        # self._set_done("False")
        goal_msg = ComputePathToPose.Goal()

        # Start
        goal_msg.start = PoseStamped()
        goal_msg.start.header.frame_id = 'map'
        goal_msg.start.pose.position.x = float(start[0])
        goal_msg.start.pose.position.y = float(start[1])
        goal_msg.start.pose.orientation = start[2]

        # Goal
        goal_msg.goal = PoseStamped()
        goal_msg.goal.header.frame_id = 'map'
        goal_msg.goal.pose.position.x = float(goal[0])
        goal_msg.goal.pose.position.y = float(goal[1])
        goal_msg.goal.pose.orientation = start[2]
        
        # Send
        send_future = self.ac_compute_path.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_future)

        goal_handle = send_future.result()

        if not goal_handle.accepted:
            self.get_logger().warn("Path computing goal rejected by planner")
            return None, 1e5
        else:
            self.get_logger().info("Path computing goal accepted by planner")
        
        # Wait the result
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
        
        # self._set_done(True)
        return path, distance
    
    def navigate(self,start,x, y, oriantation,sync=True):
        self._last_nav_start = start
        self._last_nav_goal = (x,y,oriantation)
        self._set_done(False)
        
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation = oriantation
        goal.pose = p
        self.get_logger().info(f"Navigation Goal x: {x:.2f} y: {y:.2f}")
        
        # send goal and wait
        # send_goal_future = self.ac_navigate.send_goal_async(goal,feedback_callback=self._navigate_feedback_cb)
        send_goal_future = self.ac_navigate.send_goal_async(goal)
        
        if sync:
            rclpy.spin_until_future_complete(self,send_goal_future)
            
            goal_handle = send_goal_future.result()
            
            if not goal_handle.accepted:
                self.get_logger().info(" Navigation Goal rejected!")
                self._done = True
                return False
            
            # wait result
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result_future)
            result = result_future.result().result
            status = result_future.result().status
            
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info("Navigation succeeded!")
                self._set_done(True)
                return True
            else:
                self.get_logger().info(f"Navigation failed with status: {status}")
                self._set_done(True)

                return False
        else:
            send_goal_future.add_done_callback(self._navigate_goal_response_callback)
    
    def _navigate_feedback_cb(self, feedback_msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_feedback_log_time < 3.5:  # 1 saniyede bir log
            return
        self._last_feedback_log_time = now

        fb = feedback_msg.feedback
        self.get_logger().info(f'[Feedback] Distance Remaining = {fb.distance_remaining:.2f}')
        
    def _navigate_goal_response_callback(self, future: Future):
        """
        Called when the action server responds to our goal request.
        """
        try:
            goal_handle = future.result()  # GoalHandle alıyoruz
            if not goal_handle.accepted:
                self.get_logger().warn("Goal rejected by server!")

                return False
            
            self.get_logger().info("Goal accepted by server, waiting for result...")
            
            # Sonucu almak için callback ekle
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self._navigate_result_callback)
        
        except Exception as e:
            self.get_logger().error(f"Exception in goal response callback: {e}")
            
    def _navigate_result_callback(self, future: Future):
        """
        Called when the action server has finished executing the goal.
        Handles success, abort, or cancel.
        """
        try:
            wrapped_result = future.result()  # WrappedResult alıyoruz
            result_msg = wrapped_result.result   # NavigateToPose.Result tipi
            status = wrapped_result.status      # GoalStatus enum

            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info("Goal successfully completed!")
            elif status == GoalStatus.STATUS_ABORTED:
                self.get_logger().warn("Goal aborted! (Path not found or error)")
                self._send_to_close_point()
            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().info("Goal canceled!")
                self._send_to_close_point()
            else:
                self.get_logger().info(f"Goal finished with status: {status}")

        except Exception as e:
            self.get_logger().error(f"Exception in result callback: {e}")

        finally:
            # Her durumda goal bittiğinde flag'i True yapıyoruz
            self._set_done(True)

    def _send_to_close_point(self):
        if self._last_nav_goal is None or self._last_nav_start is None:
            return
        # pth,dist = self.compute_path(self._last_nav_start,self._last_nav_goal)
        
        self.get_logger().info("Sending to backup point of step of path")
        x1,y1,_ = self._last_nav_start
        x2,y2,_ = self._last_nav_goal
        t_x = x1 + (x2 - x1) / 5 * 4 
        t_y = y1 + (y2 - y1) / 5 * 4
        self.navigate(self._last_nav_start, t_x, t_y, self._last_nav_goal[2])
        
        
    # def _send_to_close_point(self):
    #     if self._last_nav_goal is None or self._last_nav_start is None:
    #         return
    #     pth,dist = self.compute_path(self._last_nav_start,self._last_nav_goal)
        
    #     if not pth:
    #         self.get_logger().info("On Sending to backup point process path not computed")
    #     elif len(pth) == 0:
    #         # send to euclidian 1/10 step, blind fly
    #         x1,y1,_ = self._last_nav_start
    #         x2,y2,_ = self._last_nav_goal
    #         t_x = x1 + (x2 - x1) / 5
    #         t_y = y1 + (y2 - y1) / 5

    #         self.get_logger().info("Sending to backup point of step of path (1/10)")
    #         self.navigate(self._last_nav_start, t_x, t_y, self._last_nav_goal[2])
            
    #     elif len(pth) == 1:
    #         # send to euclidian half
    #         x1,y1,_ = self._last_nav_start
    #         x2,y2,_ = self._last_nav_goal
    #         t_x = x1 + (x2 - x1) / 2
    #         t_y = y1 + (y2 - y1) / 2
    #         self.get_logger().info("Sending to backup point of half path. Only 1 frontier found")
    #         self.navigate(self._last_nav_start, t_x, t_y, self._last_nav_goal[2])
            
    #     elif len(pth) > 1:
    #         idx = int(len(pth) / 4 * 3 )
    #         backup_point = pth[idx]
    #         self.get_logger().info("Sending to backup point of path /4 *3")
    #         self.navigate(self._last_nav_start,backup_point.pose.position.x, backup_point.pose.position.y, self._last_nav_goal[2])
              
    def _set_done(self, p):
        self._done = p
        self.get_logger().info(f"Changed done status to {p}")
        
    def is_done(self):
        self.get_logger().info(f"Done Status {self._done}")
        return self._done
    

 