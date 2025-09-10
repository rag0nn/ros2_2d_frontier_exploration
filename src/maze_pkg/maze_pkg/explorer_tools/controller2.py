from typing import Tuple, List
from .frontiers import Frontier
from .navigation import NavClient, NavPathPlanner
import logging
import yaml
from ament_index_python.packages import get_package_share_directory
import os

import math
import numpy as np

def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'explorer.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)
    
class Controller:
    
    def __init__(self,namespace=""):
        self.navigator = NavClient(namespace=namespace)
        self.path_planner = NavPathPlanner(namespace=namespace)
        self.config = load_config()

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

                pth, distance = self.path_planner.compute_path(robot_coordinate,frt.centroid)

                distances.append(distance)
        
        return distances
    
    
    def _select_target(self, frontiers: List[Frontier], distances: List[float]) -> Frontier:
        weight_distance = self.config["controller"]["frontier_selection"]["distance"]
        weight_size = self.config["controller"]["frontier_selection"]["size"]
        scores = []
        
        # target distances
        print("Target Distances (m): ", distances)
        d_min = min(distances)
        d_max = max(distances)
        
        if len(distances) > 1:
            distances = [(d- d_min) / (d_max - d_min) for d in distances] # 0-1 scalization
        else:
            distances = [1.0]
            
        # target sizes
        sizes = [frt.area for frt in frontiers]
        
        s_min = min(sizes)
        s_max = max(sizes)
        
        if len(sizes) > 1:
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
            out_text += (f"size: {i:.2f} dist: {j:.2f} score: {k:.2f} frt_coor: {frontiers[t].centroid[0]:.2f}, {frontiers[t].centroid[1]:.2f}")
            if t == chosen_index:
                out_text += " <<<"
            out_text += "\n"
            
        print(out_text)
        
        return frontiers[chosen_index]
        
    def to_target_async(self, robot_coordinate: Tuple[float,float,float], frontiers: List[Frontier]):
        if len(frontiers) != 1:
            distances = self._calculate_distance(robot_coordinate,frontiers)
            logging.info(f"Distances: {distances}")
            target_frontier = self._select_target(frontiers,distances)
            self.navigator.send_goal_async(target_frontier.centroid[0],target_frontier.centroid[1],robot_coordinate[2])
        else:
            backup_cell = frontiers[0].backup_cell
            logging.info(f"Only one frontier. Sending to backup Cell: {backup_cell}")
            self.navigator.send_goal_async(backup_cell[0],backup_cell[1],robot_coordinate[2]) 

    def to_target_sync(self,robot_coordinate: Tuple[float,float,float], frontiers: List[Frontier]):
        if len(frontiers) != 1:
            distances = self._calculate_distance(robot_coordinate,frontiers)
            logging.info(f"Distances: {distances}")
            target_frontier = self._select_target(frontiers,distances)
            result = self.navigator.send_goal_sync(target_frontier.centroid[0],target_frontier.centroid[1],robot_coordinate[2])
        else:
            backup_cell = frontiers[0].backup_cell
            logging.info(f"Only one frontier. Sending to backup Cell: {backup_cell}")  
            result = self.navigator.send_goal_sync(backup_cell[0],backup_cell[1],robot_coordinate[2])

        if result in [5,6,None]: # CANCALED, ABORTED
            return False
        else:
            return True