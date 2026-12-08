#!/usr/bin/env python3
import rclpy  # type: ignore
from rclpy.node import Node  # type: ignore
from sensor_msgs.msg import LaserScan  # type: ignore
from std_msgs.msg import String  # type: ignore
import numpy as np
import math
from nav_msgs.msg import Odometry  # type: ignore



def yaw_from_quaternion(q):
    """Yaw [rad] of a geometry_msgs Quaternion (replaces tf_transformations, which is not a dependency of the package)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')

        # Subscribers
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(String, '/high_level_cmd', 10)

        # Internal data
        self.scan = None
        self.yaw = 0.0
        self.min_dist = 0.6
        self.wall_found = False

        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)

        # State Machine Variables
        # FORWARD -> STOPPING -> TURNING -> FORWARD
        self.target_initialized = False
        self.state = 'FORWARD' 
        self.target_yaw = 0.0
        self.braking_start_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.main_control_loop) 

        self.get_logger().info("Minimal WALL FOLLOWER started.")

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q)
        self.yaw = yaw

    def scan_callback(self, msg):
        self.scan = np.array(msg.ranges)
    
    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))
    
    def calculate_next_cardinal_target(self):
        new_target = self.target_yaw + math.pi / 2
        self.target_yaw = self.normalize_angle(new_target)
        
        self.get_logger().info(f"New target: {self.target_yaw:.2f} rad")


    def main_control_loop(self):
        if self.scan is None:
            self.cmd_pub.publish(String(data="stop"))
            return
        
        cmd = String()
        current_time = self.get_clock().now()
        
        center = len(self.scan) // 2
        front = self.scan[center - 10 : center + 10]
        front[np.isinf(front)] = 10.0
        front[np.isnan(front)] = 10.0
        front_min = float(np.min(front))

        if self.state == 'FORWARD':            
            if front_min < self.min_dist:                
                if not self.target_initialized:
                    self.calculate_next_cardinal_target()
                    self.target_initialized = True
                self.state = 'BRAKING' 
                self.braking_start_time = current_time 
                self.get_logger().warn(f"Wall at {front_min:.2f} m. Target: {self.target_yaw:.2f} rad. Turning.")
                cmd.data = "stop" 
            else:
                cmd.data = "forward"
                self.target_initialized = False

        elif self.state == 'BRAKING':
            time_elapsed = (current_time - self.braking_start_time).nanoseconds / 1e9
            if time_elapsed < 0.2: 
                cmd.data = "stop"
            else:
                self.state = 'TURNING'
                cmd.data = "stop"   # was left empty: move.py warned "Unknown command" on every turn
                self.get_logger().info('BRAKING finished. Starting TURNING.')
                
        elif self.state == 'TURNING':
            error = self.normalize_angle(self.target_yaw - self.yaw)
            TURNING_ERROR_THRESHOLD = 0.05
            SLOW_TURN_THRESHOLD = 0.2     
            
            if abs(error) > TURNING_ERROR_THRESHOLD:
                
                if abs(error) > SLOW_TURN_THRESHOLD:
                    turn_cmd = "left" if error > 0 else "right" 
                else:
                    turn_cmd = "turn_slow_left" if error > 0 else "turn_slow_right"
                cmd.data = turn_cmd
            else:
                self.state = 'FORWARD'
                cmd.data = "forward"
                self.get_logger().warn("90 deg turn completed -> FORWARD.")

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()