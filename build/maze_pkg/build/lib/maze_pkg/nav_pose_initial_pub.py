import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
import yaml
from ament_index_python.packages import get_package_share_directory
import os


def load_config():
    config_path = os.path.join(
        get_package_share_directory('maze_pkg'),
        'config',
        'tb3_maze_world.yaml'
    )
    with open(config_path, 'r') as f:
        return yaml.safe_load(f)

class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('initial_pose_publisher')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.config = load_config()
        # 0.5 saniye sonra bir kere çalıştır
        self.create_timer(0.5, self.publish_and_exit)

    def publish_and_exit(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.config['navigation']['initial_x']
        msg.pose.pose.position.y = self.config['navigation']['initial_y']
        msg.pose.pose.orientation.w = 1.0

        self.pub.publish(msg)
        self.get_logger().info(f"Initial pose gönderiliyor... x: {msg.pose.pose.position.x} y: {msg.pose.pose.position.y}")

        # Node'u kapat
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    rclpy.spin(node)  # normal spin
    node.destroy_node()


if __name__ == '__main__':
    main()
