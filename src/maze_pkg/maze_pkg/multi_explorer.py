import rclpy
from rclpy.node import Node
import time 
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from .explorer_tools.frontiers import FrontierExplorer, Frontier
from .explorer_tools.multi_controller import ControllerMulti
import yaml
from ament_index_python.packages import get_package_share_directory
import os


NAME = 'explorer_multi_node'
PUB_TOPICS = {"markers" : "marker_array"}
SUB_TOPICS = {"map" : "merge_map",
              "r1_odom" : "robot1/odom",
              "r2_odom" : "robot2/odom",
              }

def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'explorer.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
class ExplorerNode(Node):
    def __init__(self):
        super().__init__(NAME)
        
        self.config = load_config()
        self.controller = ControllerMulti()
        self.frontier_explorer = FrontierExplorer(
            merge_distance=self.config["frontier_explorer"]["merge_distance"],
            min_area_threshold=self.config["frontier_explorer"]["min_area_threshold"]
        )        
        
        self.sub_map = self.create_subscription(
            OccupancyGrid,    
            SUB_TOPICS["map"],            
            self._listener_map_callback, 
            10                      
        )
        self.sub_odom1 = self.create_subscription(
            Odometry,    
            SUB_TOPICS["r1_odom"],            
            self._listener_odom1_callback, 
            10                      
        )
        
        self.sub_odom2= self.create_subscription(
            Odometry,    
            SUB_TOPICS["r2_odom"],            
            self._listener_odom2_callback, 
            10                      
        )
        self.pub_frontier_markers = self.create_publisher(
            MarkerArray,
            PUB_TOPICS["markers"],
            10
        )
        
        self.get_logger().info(f"Subscriber: {NAME} started...")
        
        self.last_detection_time = time.time()
        self.last_odom1_time = None
        self.last_odom2_time = None
        self.last_map_time = None
        self.counter_detection_time = 0
        
        self.current_map = None
        self.current_robot1_coor = None
        self.current_robot2_coor = None
        
        sending_type = self.config["controller"]["navigation"]["decision_type"]
        if sending_type == "periodic":
            self.get_logger().info("Starting {Periodic}")
            self.periodic()
        elif sending_type == "on_complete":
            self.get_logger().info("Starting {on_complete}")
            self.on_complete()
        else:
            self.get_logger().error(f"Wrong configuration argument [ sending_type: {sending_type} ]")
        
        
    def _listener_map_callback(self, msg_grid_map: OccupancyGrid):
        # listen
        self.get_logger().info('Map updated')
        self.last_map_time = time.time()
        self.current_map = msg_grid_map

    def _listener_odom1_callback(self, msg_odom: Odometry):
        self.last_odom1_time = time.time()
        self.current_robot1_coor = msg_odom.pose.pose.position.x, msg_odom.pose.pose.position.y, msg_odom.pose.pose.orientation
        
    def _listener_odom2_callback(self, msg_odom: Odometry):
        self.last_odom2_time = time.time()
        self.current_robot2_coor = msg_odom.pose.pose.position.x, msg_odom.pose.pose.position.y, msg_odom.pose.pose.orientation
        
    def _new_message_checker(self):
        now = time.time()

        # MAP kontrolü
        if self.last_map_time is None or (now - self.last_map_time) >= 1.0:
            self.get_logger().warn("Waiting new map message...")
            while rclpy.ok() and (self.last_map_time is None or (time.time() - self.last_map_time) >= 1.0):
                rclpy.spin_once(self, timeout_sec=0.1)  # yeni mesaj bekle
            self.get_logger().info("Got map massage.")

        # ODOM1 kontrolü
        if self.last_odom1_time is None or (now - self.last_odom1_time) >= 1.0:
            self.get_logger().warn("Waiting new odom1 message...")
            while rclpy.ok() and (self.last_odom1_time is None or (time.time() - self.last_odom1_time) >= 1.0):
                rclpy.spin_once(self, timeout_sec=0.1)  # yeni mesaj bekle
            self.get_logger().info("Got odom message.")
            
        # ODOM2 kontrolü
        if self.last_odom2_time is None or (now - self.last_odom2_time) >= 1.0:
            self.get_logger().warn("Waiting new odom2 message...")
            while rclpy.ok() and (self.last_odom2_time is None or (time.time() - self.last_odom2_time) >= 1.0):
                rclpy.spin_once(self, timeout_sec=0.1)  # yeni mesaj bekle
            self.get_logger().info("Got odom message.") 
        time.sleep(1)          
        
    def publish_frontier_markers(self, frontiers):
        frontier_marker_array = self.frontier_explorer.convert_frontiers_to_marks(frontiers)
        for i in frontier_marker_array.markers:
            i:Marker    
            i.header.frame_id = "map" 
            i.header.stamp = self.get_clock().now().to_msg()
            # print("Frontier at: ",i.pose.position.x,", ", i.pose.position.y)
        self.pub_frontier_markers.publish(frontier_marker_array)   
    
    def detect_and_navigate(self):
        current_time = time.strftime("%H:%M:%S", time.localtime(time.time()))
        self.get_logger().info(f"Det-nav Process {self.counter_detection_time} [{current_time}]")
        
        self._new_message_checker()
        frontiers = self.frontier_explorer.compute(self.current_map)
        self.publish_frontier_markers(frontiers)
        
        if frontiers and len(frontiers) > 0:  
            if self.config["controller"]["navigation"]["decision_type"] == "periodic":
                self.controller.to_targets_async([self.current_robot1_coor, self.current_robot2_coor],frontiers)
            else:
                pass
                # sync_result = self.controller.to_target_sync(self.current_robot_coor, frontiers)
                # if not sync_result:  # aborted or cancaled:
                #     self.controller.to_target_sync(self.current_robot_coor, frontiers)
                #     self.get_logger().info("Goal Aborted or Cancaled. Sending to relative trip")
                #     self.controller.navigator.send_goal_sync(self.current_robot_coor[0]+0.5,self.current_robot_coor[1]+0.5,self.current_robot_coor[2])

        else:
            self.get_logger().info("Any frontier found. Robot send to relative 0.5, 0.0")
            # self.controller.navigator.send_goal_async(self.current_robot_coor[0]+0.5,self.current_robot_coor[1]+0.5,self.current_robot_coor[2])
        
        current_time = time.strftime("%H:%M:%S", time.localtime(time.time()))
        self.get_logger().info(f"Det-nav process {self.counter_detection_time} finished. {current_time}\n")
        self.counter_detection_time += 1
    
    def periodic(self):
        self.timer = self.create_timer(self.config["controller"]["navigation"]["decision_periot"], self.detect_and_navigate)
    
    def on_complete(self):
        while rclpy.ok():
            self.detect_and_navigate()
            time.sleep(0.1)  
            

        
def main(args=None):
    rclpy.init(args=args)

    node = ExplorerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
