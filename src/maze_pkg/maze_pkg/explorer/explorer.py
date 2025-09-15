import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
import time
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from ament_index_python.packages import get_package_share_directory
import yaml
import os
import numpy as np
from rclpy.executors import MultiThreadedExecutor
from typing import List
import math

from .frontiers import FrontierExplorer, Frontier
from .navigation import NavigationClient
import threading

from rclpy.callback_groups import ReentrantCallbackGroup
NAME = 'explorer_node'

# TODO


def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'explorer.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)


class ExplorerNode(Node):
    def __init__(self, navigation_client: NavigationClient, reentrant: ReentrantCallbackGroup):
        super().__init__(NAME)
        self.navigation_client = navigation_client
        
        self.reentrant = reentrant
                
        # parameters
        self.declare_parameter("namespace", "")
        self.declare_parameter("map", "map")
        self.declare_parameter("odom", "odom")
        self.declare_parameter("markers", "marker_array")

        ns = self.get_parameter("namespace").get_parameter_value().string_value
        map_topic = self.get_parameter("map").get_parameter_value().string_value
        odom_topic = self.get_parameter("odom").get_parameter_value().string_value
        marker_topic = self.get_parameter("markers").get_parameter_value().string_value

        if ns:
            map_topic = f"/{ns}/{map_topic}"
            odom_topic = f"/{ns}/{odom_topic}"
            marker_topic = f"/{ns}/{marker_topic}"

        self.ns = ns
        self.config = load_config()
        self.frontier_explorer = FrontierExplorer(
            merge_distance=self.config["frontier_explorer"]["merge_distance"],
            min_area_threshold=self.config["frontier_explorer"]["min_area_threshold"]
        )
        self.periodic = True if self.config["controller"]["navigation"]["decision_type"] == "periodic" else False

        # QoS for map
        map_qos = QoSProfile(depth=1)
        map_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = QoSReliabilityPolicy.BEST_EFFORT

        # subscriptions
        self.sub_map = self.create_subscription(
            OccupancyGrid,
            map_topic,
            self._listener_map_callback,
            map_qos,
            callback_group=self.reentrant
        )

        self.sub_odom = self.create_subscription(
            Odometry,
            odom_topic,
            self._listener_odom_callback,
            10,
            callback_group=self.reentrant
        )

        self.pub_frontier_markers = self.create_publisher(
            MarkerArray,
            marker_topic,
            10
        )

        self.get_logger().info(f"Explorer: {self.ns}/{NAME} started...")
        
        # veriables
        self.current_frontiers = None
        self.current_robot_coor = None
        self.counter_detection_time = 0
        self.on_complete_timeout_loop_count = 6
        self.on_complete_not_done_counter = 0
        
        # start process
        if self.periodic:
            self.run_periodic()
        else:
            self.run_on_complete()

    # -------------------- Input Callbacks --------------------
    def _listener_map_callback(self, msg_grid_map: OccupancyGrid):
        self.last_map_time = time.time()
        self.current_frontiers = self.frontier_explorer.compute(msg_grid_map)
        self.publish_frontier_markers(self.current_frontiers)
        self.get_logger().info("Frontiers Updated")
        
    def _listener_odom_callback(self, msg_odom: Odometry):
        self.last_odom_time = time.time()
        self.current_robot_coor = (
            msg_odom.pose.pose.position.x,
            msg_odom.pose.pose.position.y,
            msg_odom.pose.pose.orientation
        )
        # self.get_logger().info("Robot Coordinate Updated")
        
        
    # Output Callbacks
    def publish_frontier_markers(self, frontiers):
        frontier_marker_array = self.frontier_explorer.convert_frontiers_to_marks(frontiers)
        for i in frontier_marker_array.markers:
            i.header.frame_id = f"{self.ns}/map" if self.ns else "map"
            i.header.stamp = self.get_clock().now().to_msg()
        self.pub_frontier_markers.publish(frontier_marker_array)
        self.get_logger().debug("Markers Published")    

    # Calculation Callbacks
    def _calculate_distance(self, robot_coordinate, frontiers: List[Frontier]) -> List:
        path_type = self.config["controller"]["frontier_selection"]["path_type"]
        
        distances = []

        if path_type == "euclid":
            for frt in frontiers:
                x1,y1 = robot_coordinate[0], robot_coordinate[1]
                x2,y2 = frt.centroid
                distance = math.hypot(x2 - x1, y2 - y1)
                distances.append(distance)

        elif path_type == "a*":
            for frt in frontiers:
                pth,distance = self.navigation_client.compute_path(self.current_robot_coor,frt.centroid)
                if pth is None:
                    self.get_logger().warn("Pth variable is None. One goal path not calculated")
                distances.append(distance)
        
        return distances
    
    
    def _select_target(self, frontiers: List[Frontier], distances: List[float]) -> Frontier:
        weight_distance = self.config["controller"]["frontier_selection"]["distance"]
        weight_size = self.config["controller"]["frontier_selection"]["size"]
        scores = []
        
        # target distances
        # print("Target Distances (m): ", distances)
        d_min = min(distances)
        d_max = max(distances)
        
        if len(distances) > 1:
            if d_max == d_min:
                distances = [1.0 for i in range(len(distances))]
            else:
                distances = [(d- d_min) / (d_max - d_min) for d in distances] # 0-1 scalization
        else:
            distances = [1.0]
            
        # target sizes
        sizes = [frt.area for frt in frontiers]
        
        s_min = min(sizes)
        s_max = max(sizes)
        
        if len(sizes) > 1:
            if s_min == s_min:
                sizes = [1.0 for i in range(len(sizes))]
            else:
                sizes = [(s- s_min) / (s_max - s_min) + 1 for s in sizes] # 0-1 scalization
        else:
            sizes = [1.0]
        
        # scores
        for size, dist in zip(sizes, distances):
            if self.config["controller"]["frontier_selection"]["use_size_wieght"] == True:
                score = size * weight_size * 10 - dist * weight_distance
            else:
                score = -dist * weight_distance
            scores.append(score)
            
        # result
        chosen_index = np.argmax(scores)
        
        # print
        out_text = ""
        for t,(i,j,k) in enumerate(zip(sizes, distances, scores)):
            out_text += (f"coor: ({frontiers[t].centroid[0]:.2f}, {frontiers[t].centroid[1]:.2f}) size: {i:.2f} dist: {j:.2f} score: {k:.2f} ")
            if t == chosen_index:
                out_text += " <<<"
            out_text += "\n"
            
        print(out_text)
        
        return frontiers[chosen_index]

    
    def detect(self):
        frntrs = self.current_frontiers.copy()
        distances = self._calculate_distance(self.current_robot_coor,frntrs)
        target_frontier = self._select_target(frntrs,distances)    
        t_x, t_y = target_frontier.get_closest_cell((self.current_robot_coor[0], self.current_robot_coor[1]))
        # print("CLosest cell coor: ", t_x, t_y)
        if len(frntrs) != 1:
            return (t_x,t_y,self.current_robot_coor[2])
        else:
            backup_cell = frntrs[0].backup_cell
            self.get_logger().info(f"Only one frontier. Choosing backup Cell: {backup_cell}")
            return (backup_cell[0],backup_cell[1],self.current_robot_coor[2]) 


    # Execution Callbacks    
    def run_periodic(self):
        self.periot = self.config["controller"]["navigation"]["decision_periot"]
        self.get_logger().info(f"Starting with [periodic, {self.periot}]")
        self.timer = self.create_timer(
            self.periot,
            self.process_periodic,
            callback_group=self.reentrant
        )
        
    def process_periodic(self):
        self.counter_detection_time += 1
        
        # start
        current_time = time.strftime("%H:%M:%S", time.localtime(time.time()))
        self.get_logger().info(f"\n\nDet-nav Process {self.counter_detection_time} [{current_time}]")
        
        if self.current_frontiers and len(self.current_frontiers) > 0 and self.current_robot_coor:
            # send to goal
            x,y,w = self.detect()
        else:
            self.get_logger().info("No frontier found. Sending relative goal +(0.5,0.0,0.0).")
            # send to relative coordinate
            x,y,w = self.current_robot_coor[0]+0.5,self.current_robot_coor[1]+0.0, self.current_robot_coor[2]
        
        self.navigation_client.navigate(self.current_robot_coor,x,y,w,sync=False)

    def run_on_complete(self):
        self.get_logger().info(f"Starting with [on_complete]")

        
        def loop():
            while rclpy.ok():
                self.get_logger().info("Check completation status")
                self.process_on_complete()
                time.sleep(5.0)

        threading.Thread(target=loop, daemon=True).start()
            
        # self.timer = self.create_timer(10,self.process_on_complete,callback_group=self.reentrant)
    
    def process_on_complete(self):
        if self.on_complete_not_done_counter == self.on_complete_timeout_loop_count:
            self.on_complete_not_done_counter = 0
            self.navigation_client._set_done(True)
            self.get_logger().info(f"Timeout Applied ({self.on_complete_timeout_loop_count})")
   
        if self.navigation_client.is_done():
            self.counter_detection_time += 1
            
            # start
            current_time = time.strftime("%H:%M:%S", time.localtime(time.time()))
            self.get_logger().info(f"\n\nDet-nav Process {self.counter_detection_time} [{current_time}]")
            
            # process
            if self.current_frontiers and len(self.current_frontiers) > 0 and self.current_robot_coor:
                # send to goal
                x,y,w = self.detect()
            else:
                self.get_logger().info("No frontier found. Sending relative goal +(0.5,0.0,0.0).")
                # send to relative coordinate
                x,y,w = self.current_robot_coor[0]+0.5,self.current_robot_coor[1]+0.0, self.current_robot_coor[2]
            
            threading.Thread(
                target=self.navigation_client.navigate,
                args=(self.current_robot_coor, x, y, w),
                kwargs={'sync': True},
                daemon=True
            ).start()
            # self.navigation_client.navigate(self.current_robot_coor,x,y,w,sync=True)
            
            # finish
            current_time = time.strftime("%H:%M:%S", time.localtime(time.time()))
            self.get_logger().info(f"Det-nav process {self.counter_detection_time} finished. {current_time}\n")
        else:
            self.on_complete_not_done_counter += 1
            self.get_logger().info("Waiting nav client to done...")

# -------------------- Main --------------------
def main():
    rclpy.init()
    cllback_group = ReentrantCallbackGroup()
    nav_client = NavigationClient(callback_group=cllback_group)
    explorer_node = ExplorerNode(nav_client, cllback_group)

    executor = MultiThreadedExecutor()
    executor.add_node(nav_client)
    executor.add_node(explorer_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        nav_client.destroy_node()
        explorer_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
