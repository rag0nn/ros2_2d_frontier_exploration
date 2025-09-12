import yaml
import cv2
import os

import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry,OccupancyGrid
import math


class ObservationParamsAndCalculations:
    
    def __init__(self,map_gt_png, pix2meter_scale, params_path):
        self.map_gt_png = map_gt_png
        self.pix2meter_scale = pix2meter_scale
        self.params_path = params_path
        
        self.gt_map_area = self.calculate_gt_map_area()
        self.params = self.load_observation_params()
        
        print("Total gt map area: ", self.gt_map_area)
        print("Params: ",self.params)
        print("Observation Params Loaded Succesfully.")
        
    def calculate_gt_map_area(self):
        """
        Args:
            None: Not directly inputs. Contraints: PIX2METERSCALE, MAP_PNG_PATH
        Return:
            total_area (float): of space areas on map (m2)
        """
        
        image = cv2.imread(self.map_gt_png, cv2.IMREAD_GRAYSCALE)
        height,width = image.shape

        count = 0

        # Her pikseli gez
        for y in range(height):  
            for x in range(width):  
                pixel_value = image[y, x]  
                if pixel_value > 250:
                    count += 1
        
        total_area =   self.pix2meter_scale * self.pix2meter_scale * count   
        return total_area
    
    def load_observation_params(self):
        conf = None
        
        with open(self.params_path,"r") as f:
            conf = yaml.safe_load(f)

        return conf
        
class OccupanyGridMapExplorationHelper:
    
    @staticmethod
    def calculate_exploration(map: OccupancyGrid):
        # 1 hücre = resolution x resolution metre
        cell_area = map.info.resolution * map.info.resolution

        # Kaç hücre free (0)?
        free_cells = sum(1 for c in map.data if c == 0)

        # Toplam boş alan (m²)
        free_area = free_cells * cell_area

        return free_area
    
class TotalDistanceHelper:
    def __init__(self):
            
        self.last_x = None
        self.last_y = None
        self.total_distance = 0.0

    def calculate(self, odom: Odometry):
        """
        Adds given values to total distance
        Returns:
            total_distance (float): Sum of total distance
        """
        x = odom.pose.pose.position.x
        y = odom.pose.pose.position.y

        if self.last_x is not None and self.last_y is not None:
            dx = x - self.last_x
            dy = y - self.last_y
            dist = math.sqrt(dx*dx + dy*dy)
            self.total_distance += dist

        self.last_x = x
        self.last_y = y
        
        return self.total_distance
    
class GraphicHelper:
    
    def __init__(self, values, gt_area, save_path):
        self.times = []
        self.distances = []
        self.explorations_cumulated = [] 
        for time, distance, exploration in values:
            self.times.append(time)
            self.distances.append(distance)
            self.explorations_cumulated.append(exploration)
            
        self.explorations = list(self.explorations_cumulated[i]-self.explorations_cumulated[i-1] if i != 0 else 0 for i in range(len(self.explorations_cumulated)))
        self.gt_area = gt_area
        self.save_path = save_path
        if not os.path.exists(self.save_path):
            os.makedirs(self.save_path, exist_ok=True)
        
    def plot_time_exploration(self):
        """Zaman / Keşif alanı grafiği"""
        plt.figure(figsize=(8,4))

        # Renkli çizgi
        plt.plot(self.times, self.explorations, color='red', linewidth=2, label='Exploration')

        # Çizginin altını renklendir
        plt.fill_between(self.times, self.explorations, color='red', alpha=0.3)

        # Başlık ve eksenler
        plt.title("Explored Area Over Time")
        plt.xlabel("Time (s)")
        plt.ylabel("Exploration (m²)")
        plt.ylim((0,self.gt_area))

        # Otomatik konumlu not (sağ üst köşe)
        note = f"Time: {self.times[-1]} "
        plt.text(
            0.95, 0.95,                # axes koordinatları (0-1)
            note,
            transform=plt.gca().transAxes,
            fontsize=10,
            color='purple',
            ha='left',                 # sağa hizala
            va='top'                    # üste hizala
        )
        
        plt.grid(True)
        plt.legend()
        plt.savefig(f"{self.save_path}/time_exploration.png", dpi=300)
        plt.show()

    def plot_distance_exploration(self):
        """Mesafe / Keşif alanı grafiği"""
        plt.figure(figsize=(8,4))

        # Renkli çizgi
        plt.plot(self.distances, self.explorations, color='green', linewidth=2, label='Exploration')

        # Çizginin altını renklendir
        plt.fill_between(self.distances, self.explorations, color='green', alpha=0.3)

        plt.title("Explored Area vs Total Distance")
        plt.xlabel("Total Distance (m)")
        plt.ylabel("Exploration (m²)")
        plt.ylim((0,self.gt_area))
        
        # Otomatik konumlu not (sağ üst köşe)
        note = f"Distance: {self.distances[-1]} "
        plt.text(
            0.95, 0.95,                # axes koordinatları (0-1)
            note,
            transform=plt.gca().transAxes,
            fontsize=10,
            color='purple',
            ha='left',                 # sağa hizala
            va='top'                    # üste hizala
        )
        plt.grid(True)
        plt.legend()
        plt.savefig(f"{self.save_path}/distance_exploration.png", dpi=300)
        plt.show()

    def plot_time_gt_percentage_exploration(self):
        """Zaman / GT% Keşif grafiği"""
        # GT % hesapla
        gt_percentage = [100 * e / self.gt_area for e in self.explorations_cumulated]

        plt.figure(figsize=(8,4))

        # Renkli çizgi
        plt.plot(self.times, gt_percentage, color='blue', linewidth=2, label='GT % Exploration')

        # Çizginin altını renklendir
        plt.fill_between(self.times, gt_percentage, color='blue', alpha=0.3)

        plt.title("Explored Area Percentage Over Time")
        plt.xlabel("Time (s)")
        plt.ylabel("Explored % of GT")
        plt.ylim((0,100))

        # Otomatik konumlu not (sağ üst köşe)
        note = f"Max: {gt_percentage[-1]} "
        plt.text(
            0.95, 0.95,                # axes koordinatları (0-1)
            note,
            transform=plt.gca().transAxes,
            fontsize=10,
            color='purple',
            ha='left',                 # sağa hizala
            va='top'                    # üste hizala
        )

        plt.grid(True)
        plt.legend()
        plt.savefig(f"{self.save_path}/time_gt_percentage_exploration.png", dpi=300)
        plt.show()
        
    