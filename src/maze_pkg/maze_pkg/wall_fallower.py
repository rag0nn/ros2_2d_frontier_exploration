# wall_follower.py
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from enum import Enum

ANGULAR_VELOCITY_LIMIT = 0.2
LINEAR_VALOCITY_LIMIT = 2.84

class LaserSide(Enum):
    """
    Lidar bölgelerini ayırmak için kullanılan tanımlar
    
    """
    Front = (-22.5, 22.5)
    LeftFront = (22.5, 67.5)
    Left = (67.5, 112.5)
    LeftBack = (112.5, 157.5)

class RadianSection:
    """
    Lidar verisi ve LidarSide kategorisi alinarak o veri üzerindeki parselizasyon ve minimum-maximimum gibi ölçümleri yapar
    """

    def __init__(self, side: LaserSide, scan: LaserScan):
        self.side = side
        self.start_radian = math.radians(side.value[0])
        self.end_radian = math.radians(side.value[1])
        
        # alculate list indexes 
        start_idx = int((self.start_radian - scan.angle_min) / scan.angle_increment)
        end_idx = int((self.end_radian - scan.angle_min) / scan.angle_increment)
        start_idx = max(0, start_idx)
        end_idx = min(len(scan.ranges) - 1, end_idx)

        self.start_idx = start_idx
        self.end_idx = end_idx
        
        # get values
        self.ranges = scan.ranges[self.start_idx: self.end_idx+1]

    def minimum(self):
        filtered = [r for r in self.ranges if math.isfinite(r)]
        if filtered:
            return min(filtered)
        else:
            return math.inf

    def maximum(self):
        filterd = [r for r in self.ranges if math.isfinite(r)]
        if filterd:
            return max(filterd)
        else:    
            return max(math.inf)

class TurnBoundary:
    """
    Mevcut mesafeye göre dönme şiddeti ve dönme yönünü ayarlayan sınıf.
    
    """
    
    def __init__(self,min_limit_distance:float, min_limit_degree:float, max_limit_distance:float, max_limit_degree:float, turn_direction:bool):
        """
        Args:
            turn_direction (bool) : if True degree will be positive else degree will be negative
        """
        self.min_limit_distance = min_limit_distance
        self.max_limit_distance = max_limit_distance
        self.min_limit_degree = min_limit_degree
        self.max_limit_degree = max_limit_degree
        self.turn_direction = turn_direction
        
    def __contains__(self, distance):
        return self.max_limit_distance > distance > self.min_limit_distance
    
    def get_turn_degree(self, distance):
        distance = max(self.min_limit_distance, min(distance, self.max_limit_distance))  # sınırla
        ratio = (distance - self.min_limit_distance) / (self.max_limit_distance - self.min_limit_distance)
        degree = self.min_limit_degree + ratio * (self.max_limit_degree - self.min_limit_degree)
        return degree if self.turn_direction else -degree
    
    

class TurningBoundaries(Enum):
    """
    TurnBoundary sınıflarını enum halinde tutarak kullanımı kolaylaştıran sınıf.
    
    """
    FrontSideRight = TurnBoundary(0.1,90,0.35,10,False)
    LeftSideRight = TurnBoundary(0.1,10,0.3,5,False)
    LeftSideLeft = TurnBoundary(0.4,5,0.7,10,True)
    LeftSideAlignment = TurnBoundary(0.0, 0, 0.4, 45, True)
    

class Controller:
    """
    Girdiye göre robotun nasıl tepki vermesi gerektiğini hesaplayan sınıf. Twist (İlerleme ve Rotasyon) şeklinde sonuç döndürür.
    """
    def __init__(self):
        self.angular_smoothing = 1
        self.linear_smoothing = 1
    
    def calculate(self, scan:LaserScan) -> TwistStamped:
        twist = TwistStamped()
        
        left_scan_section = RadianSection(LaserSide.Left,scan)
        front_scan_section = RadianSection(LaserSide.Front,scan)
        
        front_distance = front_scan_section.minimum()
        left_distance = left_scan_section.minimum()
        
        # Önde bir engel var mı ?
        if front_distance in TurningBoundaries.FrontSideRight.value:
            turn_degree = TurningBoundaries.FrontSideRight.value.get_turn_degree(front_distance)
            twist.twist.angular.z = min(ANGULAR_VELOCITY_LIMIT,self.angular_smoothing * math.radians(turn_degree))
            
            print(f"Obstacle Detected Turning: {turn_degree} degrees for {front_distance} front distance")
        else:
            
            if left_distance in TurningBoundaries.LeftSideRight.value:
                turn_degree = TurningBoundaries.LeftSideRight.value.get_turn_degree(left_distance)
                twist.twist.angular.z = min(ANGULAR_VELOCITY_LIMIT,self.angular_smoothing * math.radians(turn_degree))
                twist.twist.linear.x = min(LINEAR_VALOCITY_LIMIT,self.linear_smoothing * max(0.05,0.08 - abs(twist.twist.angular.z)))
                print(f"Left Obstacle is near, turning to right {turn_degree} for {left_distance} distance")
                
            elif left_distance in TurningBoundaries.LeftSideLeft.value:
                turn_degree = TurningBoundaries.LeftSideLeft.value.get_turn_degree(left_distance)
                twist.twist.angular.z =  min(ANGULAR_VELOCITY_LIMIT,self.angular_smoothing * math.radians(turn_degree))
                twist.twist.linear.x =  min(LINEAR_VALOCITY_LIMIT,self.linear_smoothing * max(0.05,0.08 - abs(twist.twist.angular.z)))
                print(f"Left Obstacle is far, turning to left {turn_degree} for {left_distance} distance")
                
            else:

                front_left_section = RadianSection(LaserSide.LeftFront, scan)
                back_left_section = RadianSection(LaserSide.LeftBack, scan)
                
                fl_distance = front_left_section.minimum()
                fb_distance = back_left_section.minimum()
                
                if fl_distance == math.inf:
                    fl_distance = 0.4
                if fb_distance == math.inf:
                    fb_distance = 0.4
                    
                diff = fl_distance - fb_distance
                turn_degree =TurningBoundaries.LeftSideAlignment.value.get_turn_degree(diff)
                
                if turn_degree > 5:
                    twist.twist.angular.z = min(ANGULAR_VELOCITY_LIMIT,self.angular_smoothing * math.radians(turn_degree))
                    twist.twist.linear.x = min(LINEAR_VALOCITY_LIMIT,self.linear_smoothing * max(0.03,0.08 - abs(twist.twist.angular.z)))
                else:
                    twist.twist.linear.x = min(LINEAR_VALOCITY_LIMIT,2 * max(0.03,0.08 - abs(twist.twist.angular.z)))
                    print("Moving Directly")
                    
                
                print(f"Distance is safe. Distance: {left_distance} linearx: {twist.twist.linear.x}. Cross distance diff: {diff}. Turning {turn_degree} degree")
            
        return twist
            
        
class WallFollower(Node):
    """
    Ana çalıştırma sınıfı
    """
    def __init__(self):
        super().__init__('wall_follower')
        self.controller = Controller()
        
        self.declare_parameter("scan","scan")
        self.declare_parameter("namespace","")
        self.declare_parameter("cmd_vel","cmd_vel")
        
        scan_topic = self.get_parameter("scan").get_parameter_value().string_value
        cmd_vel_topic = self.get_parameter("cmd_vel").get_parameter_value().string_value
        ns = self.get_parameter("namespace").get_parameter_value().string_value
        
        if ns:
            scan_topic = f"{ns}/{scan_topic}"
            cmd_vel_topic = f"{ns}/{cmd_vel_topic}"
        
        self.scan_sub = self.create_subscription(
            LaserScan, scan_topic, self.scan_callback, 10)
        self.cmd_pub  = self.create_publisher(TwistStamped, cmd_vel_topic, 10)


    def scan_callback(self, scan: LaserScan):
        twist = self.controller.calculate(scan)
        twist.header.stamp = self.get_clock().now().to_msg()
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)
    rclpy.shutdown()
    
if __name__ == '__main__':
    main()



