import rclpy
from rclpy.node import Node

# Burada istediğin message tipini import et
# Örn: from std_msgs.msg import String
# Örn: from sensor_msgs.msg import Image

from rosgraph_msgs.msg import Clock

NAME = "clock_listener"
TOPICS = ["clock"]

class TimeSubscriber(Node):
    def __init__(self):
        super().__init__(NAME)
        
        # Topic adı ve mesaj tipi buradan değiştirilebilir
        self.subscription = self.create_subscription(
            Clock,                 # <--- Mesaj tipi
            TOPICS[0],              # <--- Topic adı
            self.listener_callback, # <--- Callback fonksiyonu
            10                      # QoS derinliği
        )
        self.subscription  # unused variable uyarısını önlemek için
        self.get_logger().info(f"Subsicriber: {NAME} started...")

    def listener_callback(self, msg:Clock):
        # Mesaj tipi neyse burada kullanabilirsin
        self.get_logger().info(f'Clock: "{msg.clock.sec},{msg.clock.nanosec}"')


def main(args=None):
    rclpy.init(args=args)

    node = TimeSubscriber()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
