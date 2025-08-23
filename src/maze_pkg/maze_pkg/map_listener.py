import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
import numpy as np

class MapAnalyzer(Node):
    def __init__(self):
        super().__init__('map_analyzer')
        self.subscription = self.create_subscription(
            OccupancyGrid,
            '/global_costmap/costmap',   # slam_toolbox'un çıktısı
            self.map_callback,
            10)
        self.subscription

    def map_callback(self, msg: OccupancyGrid):
        width = msg.info.width
        height = msg.info.height

        # ROS OccupancyGrid data -> numpy array (1D -> 2D)
        data = np.array(msg.data, dtype=np.int8).reshape((height, width))

        q =  np.resize(data,(50,50))
        print(q[20:30,20:30])
        # Bazı bilgileri bas
        self.get_logger().info(f"Map: {width}x{height}, resolution={msg.info.resolution}")
        unique, counts = np.unique(data, return_counts=True)
        stats = dict(zip(unique, counts))
        self.get_logger().info(f"Cell stats: {stats}")  
        # örn: {-1: 5600, 0: 4300, 100: 120}

        # Frontier tespiti (basit versiyon):
        frontier_count = self.count_frontiers(data)
        self.get_logger().info(f"Frontier hücre sayısı: {frontier_count}")

    def count_frontiers(self, grid):
        """
        Frontier = bilinmeyen hücre (-1) ile komşuluğunda en az bir free (0) hücre olan nokta
        """
        h, w = grid.shape
        frontier = 0
        for y in range(1, h-1):
            for x in range(1, w-1):
                if grid[y, x] == -1:  # bilinmeyen
                    # 8-komşu kontrolü
                    neighbors = grid[y-1:y+2, x-1:x+2].flatten()
                    if 0 in neighbors:  # en az bir komşu free
                        frontier += 1
        return frontier


def main(args=None):
    rclpy.init(args=args)
    node = MapAnalyzer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
