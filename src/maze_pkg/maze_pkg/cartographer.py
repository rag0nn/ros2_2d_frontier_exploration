
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener

import message_filters
import cv2
import numpy as np
import math

METER2PIX_SCALE = 100
CANVAS_SHAPE = (1500,1500)

class Polar2Cartesian:
    
    def _calc_offset(self, range, theta):
        """
        açıyı ve mesafeyi (range) kullanarak kartezyen koordinat hesaplamak
        """
        x = range * math.cos(theta)
        y = range * math.sin(theta)
        return x,y
    
    def _calc_angle(self, min_angle, index, angle_increment):
        """
        Başlangıç ve büyüme açılarını kullanarak her indeksteki range için açıyı bulmak
        """
        return min_angle + index * angle_increment
    
    def find_angles(self, ranges, angle_min, angle_increment):
        angles = []
        for i in range(len(ranges)):
            angle = self._calc_angle(angle_min, i, angle_increment)
            angles.append(angle)
        return angles
    
    def find_cartesian_coordines(self, ranges, angles,range_min=None, range_max=None):
        offsets = []
        for r, ang in zip(ranges, angles):
            if r is None:
                continue
            if not math.isfinite(r):
                continue
            if range_min is not None and r < range_min:
                continue
            if range_max is not None and r > range_max:
                continue
            if r > 0.0:
                offsets.append(self._calc_offset(r, ang))
        return offsets

def yaw_from_quaternion(q):
    """Quaternion -> yaw (radyan). q: geometry_msgs.msg.Quaternion"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def transform_point_2d(x, y, tx, ty, yaw):
    """2D: rotate (x,y) by yaw then translate by (tx,ty)."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    xr = c * x - s * y + tx
    yr = s * x + c * y + ty
    return xr, yr

def shortest_angle_diff(a, b):
    """a-b farkının -pi..pi aralığında kısa gösterimi"""
    diff = a - b
    while diff > math.pi:
        diff -= 2 * math.pi
    while diff < -math.pi:
        diff += 2 * math.pi
    return diff

def normalize_angle(a):
    """Normalize angle to be within [-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a

class Monitor:
    
    def __init__(self):
        self.canvas = np.ones(CANVAS_SHAPE, dtype=np.uint8) * 127
        self.world_origin = (int(CANVAS_SHAPE[0] / 2), int(CANVAS_SHAPE[1] / 2))
        
    def world_to_pixel(self, x_world, y_world):
        px = int(self.world_origin[0] + x_world * METER2PIX_SCALE)
        py = int(self.world_origin[1] - y_world * METER2PIX_SCALE)
        return px, py
        
    def paint_points(self, world_points, robot_world_xy):
        # world_points: list[(x_world, y_world)]
        # robot_world_xy: (x_world, y_world)
        robot_px = self.world_to_pixel(*robot_world_xy)

        # kalıcı çizimler (canvas üzerinde biriktir)
        for xw, yw in world_points:
            pt_px = self.world_to_pixel(xw, yw)
            # ince çizgi robot -> endpoint
            cv2.line(self.canvas, robot_px, pt_px, (200,), 1)
            # endpoint noktası
            cv2.circle(self.canvas, pt_px, 2, (0,), -1)
            
    def show(self, window_name="output"):
        disp = cv2.resize(self.canvas, (900, 900))
        cv2.imshow(window_name, disp)
        key = cv2.waitKey(30) & 0xFF
        return key
    

class Cartographer(Node):
    def __init__(self):
        super().__init__('cartographer')
        self.coor_convertion = Polar2Cartesian()
        self.monitor = Monitor()

        # MessageFilter abonelikleri
        self.odom_sub = message_filters.Subscriber(self, Odometry, '/odom')
        self.scan_sub = message_filters.Subscriber(self, LaserScan, '/scan')

        # Yaklaşık zaman eşleştirici
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.odom_sub, self.scan_sub],
            queue_size=10,
            slop=0.005,
            allow_headerless=False
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Ani sıçrama filtresi için state ve eşikler
        self.last_pose = None  # (x, y, yaw)
        self.max_trans_delta = 0.2  # metre cinsinden eşik (ayarla)
        self.max_yaw_delta = math.radians(2)  # 30 derece eşik (ayarla)

        # Eşleşme olduğunda callback tetiklenecek
        self.ts.registerCallback(self.sync_callback)

    def sync_callback(self, odom_msg: Odometry, scan_msg: LaserScan):
        self.get_logger().info(
            f"Eşleşti: Odom time={odom_msg.header.stamp.sec}.{odom_msg.header.stamp.nanosec} "
            f"Scan time={scan_msg.header.stamp.sec}.{scan_msg.header.stamp.nanosec}"
        )

        scan_frame = scan_msg.header.frame_id if hasattr(scan_msg.header, 'frame_id') else 'base_link'
        scan_stamp = scan_msg.header.stamp

        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'odom',       # hedef frame (dünya)
                scan_frame,   # kaynak frame (scan frame)
                scan_stamp
            )

            ox = trans.transform.translation.x
            oy = trans.transform.translation.y
            q = trans.transform.rotation
            oyaw = yaw_from_quaternion(q)
            # normalize et (negatif/yüksek olmasına karşı)
            oyaw = normalize_angle(oyaw)
            self.get_logger().info(f"x:{ox} y:{oy} yaw:{oyaw}")

        except Exception as e:
            self.get_logger().warn(f"TF alınamadı: {e}")
            return  # TF alınamazsa işlem yapma

        # Ani sıçrama kontrolü
        if self.last_pose is not None:
            lx, ly, lyaw = self.last_pose
            # ensure stored last yaw is normalized
            lyaw = normalize_angle(lyaw)

            dx = ox - lx
            dy = oy - ly
            trans_dist = math.hypot(dx, dy)

            # shortes_angle_diff zaten -pi..pi döndürüyor, ama normalize ile daha sağlam
            dyaw = abs(shortest_angle_diff(oyaw, lyaw))

            if trans_dist > self.max_trans_delta or dyaw > self.max_yaw_delta:
                self.get_logger().warn(
                    f"Ani sıçrama tespit edildi - atlanıyor. trans_dist={trans_dist:.3f} m, dyaw={math.degrees(dyaw):.1f} deg"
                )
                # Ani sıçrama durumunda bu scan'i atla, yine de last_pose'u güncelle
                self.last_pose = (ox, oy, oyaw)
                return

        # Lidar açılarını bul
        angles = self.coor_convertion.find_angles(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment)

        # Lidar noktalarını sensör koordinat sisteminde hesapla
        sensor_points = self.coor_convertion.find_cartesian_coordines(
            scan_msg.ranges,
            angles,
            range_max=scan_msg.range_max,
            range_min=scan_msg.range_min
        )

        # Sensör koordinatlarını dünya koordinatına çevir
        world_points = []
        for sx, sy in sensor_points:
            wx, wy = transform_point_2d(sx, sy, ox, oy, oyaw)
            world_points.append((wx, wy))

        self.monitor.paint_points(world_points, (ox, oy))
        self.monitor.show()

        # Başarılı işleme sonrası last_pose'u normalize edip güncelle
        self.last_pose = (ox, oy, normalize_angle(oyaw))

def main(args=None):
    rclpy.init(args=args)
    node = Cartographer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
