from typing import Tuple, List
from .frontiers import Frontier
from .navigation import NavClient, NavPathPlanner
import logging
import yaml
from ament_index_python.packages import get_package_share_directory
from scipy.optimize import linear_sum_assignment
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
    
class Robot:
    
    def __init__(self, coordinates: Tuple[float, float, float], name:str ):
        self.x, self.y, self.w = coordinates
        self.coordinates = coordinates
        self.name = name
        self.distances = None
        self.costs = None
        self.target:Frontier = None
        self.navigator = NavClient()
        self.step_cnt = 0
        
    def set_distances(self,distances):
        self.distances = distances
        self.step_cnt += 1
        
    def set_costs(self,costs):
        self.costs = costs
        self.step_cnt += 1
        
    def set_target(self,target_coordinate):
        self.target = target_coordinate
        self.step_cnt += 1
        
    def send_to_target_async(self, single_frontier=False):
        if self.step_cnt % 3 != 0:
            logging.error(f"Step counter: {self.step_cnt}. One step is not passed")
            return
        
        if single_frontier:
            logging.info(f" |{self.name}: Sending to backup cell {self.target.backup_cell[0]:.2f},{self.target.backup_cell[1]:.2f}")
            self.navigator.send_goal_async(self.target.backup_cell[0],self.target.backup_cell[1],self.w)
        else:
            logging.info(f" |{self.name}: Sending to frontier {self.target.centroid[0]:.2f} {self.target.centroid[1]:.2f}")
            self.navigator.send_goal_async(self.target.centroid[0], self.target.centroid[1], self.w)
            
class ControllerMulti:
    
    def __init__(self):
        self.config = load_config()
        self.path_planner = NavPathPlanner()
    
    def _calculate_distance(self, robot:Robot, frontiers: List[Frontier]) -> List:
        path_type = self.config["controller"]["frontier_selection"]["path_type"]
        
        distances = []

        if path_type == "euclid":
            for frt in frontiers:
                x1,y1 = robot.x, robot.y
                x2,y2 = frt.centroid
                distance = math.hypot(x2 - x1, y2 - y1)
                distances.append(distance)

        elif path_type == "a*":
            for frt in frontiers:

                pth, distance = self.path_planner.compute_path(robot.coordinates,frt.centroid)

                distances.append(distance)
        
        return distances
    
    
    def _select_targets(self, robots:List[Robot], frontiers: List[Frontier])->dict[Robot,Frontier]:
        weight_distance = self.config["controller"]["frontier_selection"]["distance"]
        weight_size = self.config["controller"]["frontier_selection"]["size"]
        
        def _cost_func(distance, size):
            return distance * weight_distance * 10 - size * weight_size
        
        for robot in robots:
            costs = []
            for i,frt in enumerate(frontiers):
                cost = _cost_func(robot.distances[i],frt.area)
                costs.append(cost)
            robot.set_costs(costs)
        
        cost_matrix = []
        for robot in robots:
            cost_matrix.append(robot.costs)
        cost_matrix = np.array(cost_matrix)
                
                
        row_ind, col_ind = linear_sum_assignment(cost_matrix)
        for r, c in zip(row_ind, col_ind):
            print(f"Robot: {r} -> Mission {c} (Cost = {cost_matrix[r, c]})")
            robots[r].set_target(frontiers[c])    
        
    def to_targets_async(self, robot_coordinates: List[Tuple[float,float,float]], frontiers: List[Frontier]):
        if len(frontiers) == 0:
            print("Any frontier found!")
            return None
        
        # build robots
        robots = list(Robot(coor, f"robot_{i}") for i, coor in enumerate(robot_coordinates))
        
        # assign distances to robots for each frontier
        for robot in robots:
            dists = self._calculate_distance(robot, frontiers)
            robot.set_distances(dists)
        
        # find conjugations
        self._select_targets(robots,frontiers)
        
        for rbt in robots:
            rbt.send_to_target_async(single_frontier = True if len(frontiers) == 1 else False)
        
    
    def to_targets_sync(self):
        pass