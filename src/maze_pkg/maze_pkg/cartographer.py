import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose

import message_filters
import cv2
import numpy as np
import math
from typing import List, Tuple

METER2PIX_SCALE = 100
CANVAS_SHAPE = (1500, 1500)
START_ORIGIN = (int(CANVAS_SHAPE[0] / 2), int(CANVAS_SHAPE[1] / 2))


class Polar2Cartesian:

    def _calc_offset(self, rng: float, theta: float) -> Tuple[float, float]:
        x = rng * math.cos(theta)
        y = rng * math.sin(theta)
        return x, y

    def _calc_angle(self, min_angle: float, index: int, angle_increment: float) -> float:
        return min_angle + index * angle_increment

    def find_angles(self, ranges, angle_min, angle_increment):
        angles = []
        for i in range(len(ranges)):
            angle = self._calc_angle(angle_min, i, angle_increment)
            angles.append(angle)
        return angles

    def find_cartesian_coordines(self, ranges, angles, range_min=None, range_max=None):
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


class Monitor:

    def __init__(self):
        self.canvas = np.ones(CANVAS_SHAPE, dtype=np.uint8) * 127
        self.start_origin = START_ORIGIN
        self.robot_pixel = START_ORIGIN

    def scale_and_convert(self, odom_points: List[Tuple[float, float]]) -> List[Tuple[int, int]]:
        new = []
        for x, y in odom_points:
            new_x = self.start_origin[0] + int(x * METER2PIX_SCALE)
            new_y = self.start_origin[1] - int(y * METER2PIX_SCALE)
            new.append((new_x, new_y))
        return new

    def update_robot_pixel(self, pose: Pose):
        self.robot_pixel = (
            self.start_origin[0] + int(pose.position.x * METER2PIX_SCALE),
            self.start_origin[1] - int(pose.position.y * METER2PIX_SCALE)
        )

    def paint_points(self, endpoints: List[Tuple[int, int]]):
        for x, y in endpoints:
            cv2.line(self.canvas, self.robot_pixel, (x, y), (200,), 1)
        for x, y in endpoints:
            cv2.circle(self.canvas, (x, y), 2, (0,), -1)

    def show(self):
        disp = cv2.resize(self.canvas, (900, 900))
        cv2.imshow("output", disp)
        cv2.waitKey(1)


class Cartographer(Node):
    def __init__(self):
        super().__init__('cartographer')
        self.coor_convertion = Polar2Cartesian()
        self.monitor = Monitor()
        
        self.declare_parameter("namespace","")
        self.declare_parameter("odom","odom")
        self.declare_parameter("scan","scan")
        
        ns = self.get_parameter("namespace").get_parameter_value().string_value
        odom_topic = self.get_parameter("odom").get_parameter_value().string_value
        scan_topic = self.get_parameter("scan").get_parameter_value().string_value
        if ns:
            scan_topic = f"{ns}/{scan_topic}"
            odom_topic = f"{ns}/{odom_topic}"
            
        # MessageFilter abonelikleri
        self.odom_sub = message_filters.Subscriber(self, Odometry, odom_topic)
        self.scan_sub = message_filters.Subscriber(self, LaserScan, scan_topic)

        # Yaklaşık zaman eşleştirici
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.odom_sub, self.scan_sub],
            queue_size=10,
            slop=0.005,
            allow_headerless=False
        )

        # TF ve lookup tamamen kaldırıldı — odom pozu üzerinden ilerleyecek
        self.ts.registerCallback(self.sync_callback)

    def _quat_to_yaw(self, qx, qy, qz, qw) -> float:
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        return math.atan2(siny_cosp, cosy_cosp)

    def _transform_points_by_pose(self, pose: Pose, points: List[Tuple[float, float]]) -> List[Tuple[float, float]]:
        """
        Sensör (robot gövdesi) frame'indeki 2D noktaları (x,y metre) doğrudan odom/world
        frame'ine çevirir: önce robot yaw ile döndür, sonra odom pozuna translate et.
        (sensör offset'i yok kabul edildi — sensör robot merkezinde kabul ediliyor)
        """
        px = pose.position.x
        py = pose.position.y
        q = pose.orientation
        yaw = self._quat_to_yaw(q.x, q.y, q.z, q.w)
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        transformed = []
        for x, y in points:
            rx = cos_y * x - sin_y * y
            ry = sin_y * x + cos_y * y
            transformed.append((px + rx, py + ry))
        return transformed

    def sync_callback(self, odom_msg: Odometry, scan_msg: LaserScan):
        self.get_logger().info(
            f"Eşleşti: Odom time={odom_msg.header.stamp.sec}.{odom_msg.header.stamp.nanosec} "
            f"Scan time={scan_msg.header.stamp.sec}.{scan_msg.header.stamp.nanosec}"
        )

        # 1) Lidar açılarını bul
        angles = self.coor_convertion.find_angles(scan_msg.ranges, scan_msg.angle_min, scan_msg.angle_increment)

        # 2) Lidar noktalarını sensör koordinatında hesapla (metre)
        sensor_points = self.coor_convertion.find_cartesian_coordines(
            scan_msg.ranges,
            angles,
            range_max=scan_msg.range_max,
            range_min=scan_msg.range_min
        )

        if not sensor_points:
            return

        # 3) TF'i tamamen atlayıp, doğrudan odom pozuna göre dönüştür
        odom_points = self._transform_points_by_pose(odom_msg.pose.pose, sensor_points)

        # 4) Monitor güncelle
        self.monitor.update_robot_pixel(odom_msg.pose.pose)

        # 5) Piksel dönüşümü
        pixel_points = self.monitor.scale_and_convert(odom_points)

        # 6) Çiz ve göster
        self.monitor.paint_points(pixel_points)
        self.monitor.show()


def main(args=None):
    rclpy.init(args=args)
    node = Cartographer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
