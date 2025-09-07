import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

class TwistBridge(Node):
    def __init__(self):
        super().__init__('twist_bridge')
        topic1 = '/cmd_vel'
        topic2 = '/cmd_vel_stamped'
        self.sub = self.create_subscription(Twist, topic1, self.callback, 10)
        self.pub = self.create_publisher(TwistStamped, topic2, 10)
        self.get_logger().info("Bridge started")

    def callback(self, msg):
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'base_link'
        stamped.twist = msg
        self.pub.publish(stamped)

def main(args=None):
    rclpy.init(args=args)
    node = TwistBridge()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
