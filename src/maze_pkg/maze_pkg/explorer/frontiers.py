#!/usr/bin/env python3
import numpy as np
from collections import deque
from typing import List, Tuple
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray
import math

Cell = Tuple[int, int]


class Frontier:
    """
    Tek bir frontier alanını temsil eden sınıf.
    """

    def __init__(self, cells: List[Cell], origin: Tuple[float, float], resolution: float):
        """
        :param cells: Frontier hücreleri listesi (row, col)
        :param origin: occupancy grid orijin koordinatı (x, y)
        :param resolution: grid çözünürlüğü (metre/hücre)
        """
        self.cells = cells
        self.origin = origin
        self.resolution = resolution
        self.area = len(cells) * (resolution ** 2)
        self.centroid = self._compute_centroid_world()
        self.backup_cell = self._compute_backup_cell()
        
    def _compute_centroid_world(self) -> Tuple[float, float]:
        """ Frontierin dünya koordinatlarında centroidini hesaplar """
        arr = np.array(self.cells, dtype=float)
        row_mean, col_mean = arr[:, 0].mean(), arr[:, 1].mean()
        ox, oy = self.origin
        x = ox + (col_mean + 0.5) * self.resolution
        y = oy + (row_mean + 0.5) * self.resolution
        return (x, y)
    
    def get_closest_cell(self, coordinate: Tuple[float, float]) -> Tuple[float, float]:
        p_x, p_y = coordinate
        ox, oy = self.origin
        
        dists = []
        world_cells = []
        for row, col in self.cells:
            abs_x = ox + (col + 0.5) * self.resolution
            abs_y = oy + (row + 0.5) * self.resolution
            dist = math.hypot(abs_x - p_x, abs_y - p_y)
            dists.append(dist)
            world_cells.append((abs_x, abs_y))
            
        idx = np.argmin(dists)
        
        closest_x, closest_y = world_cells[idx]

        ce_x, ce_y = self.centroid
            
        alpha = 0.5  # closest cell'e daha yakın (4/5 oranında)
        res_x = (1 - alpha) * ce_x + alpha * closest_x
        res_y = (1 - alpha) * ce_y + alpha * closest_y

        return (res_x,res_y)
            

    def _compute_backup_cell(self) -> Tuple[float, float]:
        """
        En büyük cell'i seçer (örneğin row+col toplamına göre) ve dünya koordinatına çevirir
        """
        if not self.cells:
            return (0.0, 0.0)
        # row+col toplamına göre en büyük cell'i seçiyoruz
        max_cell = max(self.cells, key=lambda c: c[0] + c[1])
        row, col = max_cell
        ox, oy = self.origin
        x = ox + (col + 0.5) * self.resolution
        y = oy + (row + 0.5) * self.resolution
        return (x, y)

class FrontierExplorer:
    """
    OccupancyGrid alarak frontierleri bulan ve Frontier nesneleri listesi döndüren sınıf.
    """

    def __init__(self, merge_distance: float = 0.05, min_area_threshold: float = 0.3):
        """
        :param merge_distance: Birden fazla frontier birbirine bu mesafeden yakınsa merge edilir (metre)
        :param min_area_threshold: Minimum frontier alanı (m^2). Bu eşikten küçükler atılır
        """
        self.grid: np.ndarray = None
        self.resolution: float = 1.0
        self.origin: Tuple[float, float] = (0.0, 0.0)
        self.merge_distance = merge_distance
        self.min_area_threshold = min_area_threshold

    def compute(self, msg: OccupancyGrid) -> List[Frontier]:
        """
        OccupancyGrid mesajını alır ve frontier nesneleri listesi döndürür.
        :param msg: nav_msgs.msg.OccupancyGrid
        :return: List[Frontier]
        """
        self._from_msg(msg)
        mask = self._frontier_mask()
        comps = self._extract_frontiers(mask)
        merged = self._merge_close_frontiers(comps)
        # alan threshold ile filtrele
        frontiers = [Frontier(cells=f['cells'], origin=self.origin, resolution=self.resolution)
                     for f in merged if len(f['cells']) * (self.resolution ** 2) >= self.min_area_threshold]
        
        
        return frontiers

    # ------------------ İç metotlar ------------------
    def _from_msg(self, msg: OccupancyGrid):
        self.resolution = msg.info.resolution
        self.origin = (msg.info.origin.position.x, msg.info.origin.position.y)
        self.grid = np.array(msg.data, dtype=int).reshape((msg.info.height, msg.info.width))

    def _is_frontier_cell(self, r: int, c: int) -> bool:
        if self.grid[r, c] != 0:
            return False
        h, w = self.grid.shape
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w:
                    if self.grid[rr, cc] == -1:
                        return True
        return False

    def _frontier_mask(self) -> np.ndarray:
        h, w = self.grid.shape
        mask = np.zeros_like(self.grid, dtype=bool)
        for r in range(h):
            for c in range(w):
                if self._is_frontier_cell(r, c):
                    mask[r, c] = True
        return mask

    def _extract_frontiers(self, mask: np.ndarray) -> List[List[Cell]]:
        h, w = mask.shape
        visited = np.zeros_like(mask, dtype=bool)
        comps: List[List[Cell]] = []
        neigh = [(dr, dc) for dr in (-1, 0, 1)
                           for dc in (-1, 0, 1)
                           if not (dr == 0 and dc == 0)]
        for r in range(h):
            for c in range(w):
                if mask[r, c] and not visited[r, c]:
                    q = deque([(r, c)])
                    visited[r, c] = True
                    comp: List[Cell] = []
                    while q:
                        cr, cc = q.popleft()
                        comp.append((cr, cc))
                        for dr, dc in neigh:
                            nr, nc = cr + dr, cc + dc
                            if 0 <= nr < h and 0 <= nc < w and mask[nr, nc] and not visited[nr, nc]:
                                visited[nr, nc] = True
                                q.append((nr, nc))
                    comps.append(comp)
        return comps

    def _merge_close_frontiers(self, comps: List[List[Cell]]) -> List[dict]:
        """
        Yakın frontierleri merge eder.
        Döner: [{'cells': [...] }]
        """
        centroids = [np.mean(np.array(cells, dtype=float), axis=0) for cells in comps]
        merged = []
        used = np.zeros(len(comps), dtype=bool)

        for i, c in enumerate(centroids):
            if used[i]:
                continue
            cluster_cells = list(comps[i])
            used[i] = True
            for j in range(i + 1, len(comps)):
                if used[j]:
                    continue
                dist = np.linalg.norm(c - centroids[j]) * self.resolution
                if dist <= self.merge_distance:
                    cluster_cells.extend(comps[j])
                    used[j] = True
            merged.append({'cells': cluster_cells})
        return merged
    
    @staticmethod
    def convert_frontiers_to_marks(frontiers:List[Frontier]):
        # remove previous markers
        delete_marker = Marker()
        delete_marker.action = Marker.DELETEALL
        
        # add new markers
        frontier_marker_array = MarkerArray()
        frontier_marker_array.markers.append(delete_marker)
        for i, frt in enumerate(frontiers):
            marker = Marker()
            marker.ns = "frontiers"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = frt.centroid[0]
            marker.pose.position.y = frt.centroid[1]
            marker.pose.position.z = 0.0
            marker.scale.x = frt.area * 0.25
            marker.scale.y = frt.area * 0.25
            marker.scale.z = frt.area * 0.25
            marker.color.a = 1.0
            
            marker.color.r = 1.0 
            marker.color.g = 0.0
            marker.color.b = 0.0
            frontier_marker_array.markers.append(marker)
            
        return frontier_marker_array