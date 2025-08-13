import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import os

class ScanListener(Node):

    def __init__(self):
        super().__init__('scan_listener')

        # Parametre tanımla (default olarak home dizininde scan.txt)
        self.declare_parameter('file_path', os.path.expanduser('~/scan.txt'))
        self.file_path = self.get_parameter('file_path').get_parameter_value().string_value

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

    def scan_callback(self, scan: LaserScan):
        # Terminale yaz
        print(scan)

        # Dosyaya yaz
        with open(self.file_path, 'w') as f:
            f.write(str(scan))

        self.get_logger().info(f"İlk mesaj kaydedildi: {self.file_path}")

        # Node'u durdur
        self.destroy_node()
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = ScanListener()
    rclpy.spin(node)


if __name__ == '__main__':
    main()



