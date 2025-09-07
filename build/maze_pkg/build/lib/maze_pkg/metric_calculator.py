import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
import yaml
import numpy as np
import matplotlib.pyplot as plt
import cv2
import message_filters
import os

from nav_msgs.msg import Odometry,OccupancyGrid
from rosgraph_msgs.msg import Clock

from ._metric_calculations_helper import ObservationParamsAndCalculations, OccupanyGridMapExplorationHelper, TotalDistanceHelper, GraphicHelper

# Node params
NAME = "metric_calculator"
SUB_TOPICS = ["/odom","/clock","/map"]
SERVICE_TOPICS = ["save_metrics"]

# input params
MAP_GT_PNG_PATH = "/home/enes/Desktop/basics/world_generation/images/maze9.png"
PIX2METER_SCALE = 1.2
EXPLORE_PARAMS_YAML_PATH = "/home/enes/Desktop/ene_ws/src/maze_pkg/config/explorer.yaml"

# Output params
GRAPHICS_SAVE_PATH = "/home/enes/Desktop/out"


class MetricCalculatorNode(Node):
    
    def __init__(self):
        super().__init__(NAME)
        
        # initializations
        self.observation = ObservationParamsAndCalculations(
            MAP_GT_PNG_PATH,
            PIX2METER_SCALE,
            EXPLORE_PARAMS_YAML_PATH
        )
        self.total_distance_calculator = TotalDistanceHelper()
        self.last_odom = None
        self.results = [] # time, distance, exploration
        
        # Subs
        self.odom_sub = self.create_subscription(Odometry, SUB_TOPICS[0], self.odom_callback, 10)
        self.clock_sub = self.create_subscription(Clock, SUB_TOPICS[1], self.clock_callback, 10)
        self.map_sub = self.create_subscription(OccupancyGrid,SUB_TOPICS[2], self.map_callback, 10)

        # save service
        self.srv = self.create_service(
            Trigger,
            SERVICE_TOPICS[0],  # Servis adı
            self.save_outputs_serv_callback   # Callback fonksiyon
        )

    def save_outputs_serv_callback(self, request, response):
        try:
            self.get_logger().info("Saving graphics ...")
            print(self.results)
            # Başarılı cevap
            response.success = True
            
            if self.results:
                graphics = GraphicHelper(self.results, self.observation.gt_map_area,GRAPHICS_SAVE_PATH)
                graphics.plot_distance_exploration()
                graphics.plot_time_exploration()
                graphics.plot_time_gt_percentage_exploration()
                
                with open(f"{GRAPHICS_SAVE_PATH}/conf.yaml","w") as f:
                    yaml.safe_dump(self.observation.params,f)
                response.message = f"Results (time, distance, exploration): {self.results[:10]} Graphics saved successfully to {GRAPHICS_SAVE_PATH}"
            else:
                response.message = f" Cant reached to results."
                
            
        except Exception as e:
            # Hata durumu
            response.success = False
            response.message = f"Save failed: {e}"
        return response
    
    def odom_callback(self, msg):
        self.last_odom = msg

    def clock_callback(self, msg):
        self.last_clock = msg

    def map_callback(self, msg):
        # Son /odom ve /clock değerini kullan
        if self.last_odom is not None and self.last_clock is not None:
            self.sync_logic(self.last_odom, self.last_clock, msg)   
            
    def sync_logic(self, odom_msg: Odometry, clock_msg: Clock, map_msg: OccupancyGrid):
    
        #calculations
        free_explored_area = OccupanyGridMapExplorationHelper.calculate_exploration(map_msg)
        total_transverted_area = self.total_distance_calculator.calculate(odom_msg)
        time_in_seconds = clock_msg.clock.sec + clock_msg.clock.nanosec * 1e-9
        
        self.get_logger().info(f"Step -> Clock: {time_in_seconds} TotalDistance: {total_transverted_area} ExploredArea: {free_explored_area}")
        self.results.append((time_in_seconds, total_transverted_area, free_explored_area)) # time, distance, exploration

def main(args=None):
    rclpy.init(args=args)
    node = MetricCalculatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
