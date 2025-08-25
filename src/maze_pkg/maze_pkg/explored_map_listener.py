import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

class FreeAreaCalculator(Node):
    def __init__(self):
        super().__init__('free_area_calculator')
        self.sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

    def map_callback(self, msg: OccupancyGrid):
        # 1 hücre = resolution x resolution metre
        cell_area = msg.info.resolution * msg.info.resolution

        # Kaç hücre free (0)?
        free_cells = sum(1 for c in msg.data if c == 0)

        # Toplam boş alan (m²)
        free_area = free_cells * cell_area

        self.get_logger().info(
            f"Free cells: {free_cells}, Free area: {free_area:.2f} m²"
        )

def main(args=None):
    rclpy.init(args=args)
    node = FreeAreaCalculator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
