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

# input params
MAP_GT_PNG_PATH = "/home/enes/Desktop/basics/world_generation/images/maze9.png"
PIX2METER_SCALE = 1.2
EXPLORE_PARAMS_YAML_PATH = "/home/enes/Desktop/ene_ws/src/maze_pkg/config/explorer.yaml"

# Output params
GRAPHICS_SAVE_PATH = "/home/enes/Desktop/out"


class MetricCalculatorNode(Node):
    
    def __init__(self):
        super().__init__(NAME)
        
        # params
        self.declare_parameter("odom","odom")
        self.declare_parameter("clock","clock")
        self.declare_parameter("map","map")
        self.declare_parameter("save_metrics","save_metrics")
        self.declare_parameter("gt_map_path",MAP_GT_PNG_PATH)
        self.declare_parameter("pix2meter_scale",str(PIX2METER_SCALE))
        self.declare_parameter("explorer_params_path",EXPLORE_PARAMS_YAML_PATH)
        self.declare_parameter("save_path",GRAPHICS_SAVE_PATH)
        self.declare_parameter("namespace","")
        
        odom_topic = self.get_parameter("odom").get_parameter_value().string_value
        clock_topic = self.get_parameter("clock").get_parameter_value().string_value
        map_topic = self.get_parameter("map").get_parameter_value().string_value
        save_metrics_topic = self.get_parameter("save_metrics").get_parameter_value().string_value
        self.gt_map_path = self.get_parameter("gt_map_path").get_parameter_value().string_value
        self.pix2meterscale = float(self.get_parameter("pix2meter_scale").get_parameter_value().string_value)
        self.explerer_params_path = self.get_parameter("explorer_params_path").get_parameter_value().string_value
        self.save_path = self.get_parameter("save_path").get_parameter_value().string_value
        ns = self.get_parameter("namespace").get_parameter_value().string_value
        
        if ns:
            save_metrics_topic = f"{ns}/{save_metrics_topic}"
            odom_topic = f"{ns}/{odom_topic}"
            map_topic = f"{ns}/{map_topic}"
            
        # initializations
        self.observation = ObservationParamsAndCalculations(
            self.gt_map_path,
            self.pix2meterscale,
            self.explerer_params_path
        )
        self.total_distance_calculator = TotalDistanceHelper()
        self.last_odom = None
        self.results = [] # time, distance, exploration
        
        # Subs
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.clock_sub = self.create_subscription(Clock, clock_topic, self.clock_callback, 10)
        self.map_sub = self.create_subscription(OccupancyGrid,map_topic, self.map_callback, 10)

        # save service
        self.srv = self.create_service(
            Trigger,
            save_metrics_topic,  # Servis adı
            self.save_outputs_serv_callback   # Callback fonksiyon
        )

    def save_outputs_serv_callback(self, request, response):
        try:
            self.get_logger().info("Saving graphics ...")
            print(self.results)
            # Başarılı cevap
            response.success = True
            
            if self.results:
                graphics = GraphicHelper(self.results, self.observation.gt_map_area,self.save_path)
                graphics.plot_distance_exploration()
                graphics.plot_time_exploration()
                graphics.plot_time_gt_percentage_exploration()
                
                with open(f"{self.save_path}/conf.yaml","w") as f:
                    yaml.safe_dump(self.observation.params,f)
                response.message = f"Results (time, distance, exploration): {self.results[:10]} Graphics saved successfully to {self.save_path}"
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
