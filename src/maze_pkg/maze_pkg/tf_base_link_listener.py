import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
import math

class OdomTracker(Node):
    def __init__(self):
        super().__init__('odom_tracker')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz

    def timer_callback(self):
        try:
            # odom → base_link dönüşümünü al
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'odom',       # kaynak frame
                'base_link',  # hedef frame
                rclpy.time.Time()
            )

            x = trans.transform.translation.x
            y = trans.transform.translation.y

            # Quaternion → yaw dönüşümü
            q = trans.transform.rotation
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            self.get_logger().info(f"X: {x:.2f} m, Y: {y:.2f} m, Yaw: {math.degrees(yaw):.1f}°")

        except Exception as e:
            self.get_logger().warn(f"TF alınamadı: {e}")

def main():
    rclpy.init()
    node = OdomTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
