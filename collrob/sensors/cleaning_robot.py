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

class CleaningRobot(Node):
    def __init__(self):
        super().__init__('cleaning_robot')
        
        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(String, '/high_level_cmd', 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        
        # Internal State
        self.last_scan = None
        self.yaw = 0.0                      
        self.initial_position_x = None      
        self.initial_position_y = None      
        self.min_dist = 0.6                 
        self.robot_width = 0.4              
        
        # State Machine Variables
        self.state = 'HOME_FORWARD_1'       
        self.target_initialized = False     
        self.target_yaw = 0.0               
        
        self.braking_start_time = self.get_clock().now()
        self.num_walls = 0                  
        self.sweep_count = 0                
        self.current_x = 0.0
        self.current_y = 0.0
        
        # Main timer for control logic
        self.timer = self.create_timer(0.1, self.state_machine)
        
        self.get_logger().info('CleaningRobot node started (Homing + Boustrophedon strategy).')

    # ------------------------- CALLBACKS ----------------------------

    def odom_callback(self, msg):
        # Extract pose and yaw angle from Odometry message
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q)
        self.yaw = yaw
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def scan_callback(self, msg):
        self.last_scan = np.array(msg.ranges)

    # ----------------------- METHODS -------------------------

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))
    
    def calculate_turn_target(self, angle_in_rad):
        new_target = self.yaw + angle_in_rad
        self.target_yaw = self.normalize_angle(new_target)
        self.target_initialized = True
        
        self.get_logger().info(f"Target {angle_in_rad:.2f} rad calculated. New Target: {self.target_yaw:.2f} rad")

    def is_target_reached(self):
        error = self.normalize_angle(self.target_yaw - self.yaw)
        TURNING_ERROR_THRESHOLD = 0.05
        return abs(error) <= TURNING_ERROR_THRESHOLD
    
    def get_turn_command(self):
        error = self.normalize_angle(self.target_yaw - self.yaw)
        SLOW_TURN_THRESHOLD = 0.2     
        
        if abs(error) > SLOW_TURN_THRESHOLD:
            return "left" if error > 0 else "right" 
        else:
            return "turn_slow_left" if error > 0 else "turn_slow_right"

    # ----------------------- INITIALIZATION PHASE ----------------

    def handle_initialization(self, front_min):
        cmd = String()
        current_time = self.get_clock().now()
        
        if self.state == 'HOME_FORWARD_1':
            if front_min < self.min_dist:
                self.calculate_turn_target(math.pi / 2) 
                self.state = 'BRAKING_INIT'
                self.braking_start_time = current_time
                self.num_walls += 1
                self.get_logger().warn(f'Wall 1 reached. Starting BRAKING_INIT.')
                cmd.data = "stop"
            else:
                cmd.data = "forward"
        
        elif self.state == 'HOME_FORWARD_2':
            if front_min < self.min_dist:
                self.calculate_turn_target(math.pi) 
                self.state = 'BRAKING_INIT'
                self.braking_start_time = current_time
                self.num_walls += 1 
                self.get_logger().warn(f'Wall 2 reached. Starting BRAKING_INIT.')
                cmd.data = "stop"
            else:
                cmd.data = "forward"

        elif self.state == 'BRAKING_INIT':
            time_elapsed = (current_time - self.braking_start_time).nanoseconds / 1e9
            if time_elapsed < 0.2: 
                cmd.data = "stop"
            else:
                self.state = 'TURNING_INIT'
                self.get_logger().info('BRAKING_INIT finished. Starting TURNING_INIT.')
                cmd.data = "stop"
        
        elif self.state == 'TURNING_INIT':
            if not self.is_target_reached():
                cmd.data = self.get_turn_command()
            else:
                if self.num_walls == 1:
                    self.state = 'HOME_FORWARD_2'
                    cmd.data = "forward"
                    self.get_logger().warn("Turn 90° completed -> HOME_FORWARD_2.")
                elif self.num_walls == 2:
                    self.state = 'FORWARD_SWEEP'
                    cmd.data = "forward"
                    self.get_logger().warn("Turn 180° completed. Starting FORWARD_SWEEP (Cleaning).")
        return cmd


    # ----------------------- CLEANING PHASE ------------------------------

    def handle_cleaning(self, front_min):
        cmd = String()
        current_time = self.get_clock().now()
        
        if self.state == 'FORWARD_SWEEP':
            if front_min < self.min_dist:
                self.sweep_count += 1 
                self.state = 'BRAKING' 
                self.braking_start_time = current_time 
                self.get_logger().warn(f"Opposite wall reached ({front_min:.2f}m). Sweep Count: {self.sweep_count}. Starting turn sequence.")
                cmd.data = "stop" 
            else:
                cmd.data = "forward"
        
        elif self.state == 'BRAKING':
            time_elapsed = (current_time - self.braking_start_time).nanoseconds / 1e9
            if time_elapsed < 0.2: 
                cmd.data = "stop"
            else:
                if self.sweep_count % 2 == 1:
                    # Side 1 (Odd): Turn RIGHT (-90 degrees)
                    self.calculate_turn_target(-math.pi / 2) 
                    self.get_logger().info('BRAKING finished. Starting TURN_RIGHT_90 (Odd Sweep).')
                    self.state = 'TURN_90_1'
                else:
                    # Side 2 (Even): Turn LEFT (+90 degrees)
                    self.calculate_turn_target(math.pi / 2)
                    self.get_logger().info('BRAKING finished. Starting TURN_LEFT_90 (Even Sweep).')
                    self.state = 'TURN_90_1'
                cmd.data = "stop"
        
        elif self.state == 'TURN_90_1':
            # First turn
            if not self.is_target_reached():
                cmd.data = self.get_turn_command()
            else:
                self.state = 'FORWARD_OFFSET'
                self.initial_position_x = self.current_x
                self.initial_position_y = self.current_y
                self.get_logger().warn("90° turn completed -> FORWARD_OFFSET.")
                cmd.data = "forward"

        elif self.state == 'FORWARD_OFFSET':
            # Move forward 0.4m (robot width)
            distance_travelled = math.sqrt(
                (self.current_x - self.initial_position_x)**2 + 
                (self.current_y - self.initial_position_y)**2
            )
            
            if distance_travelled < self.robot_width:
                cmd.data = "forward"
            else:
                if self.sweep_count % 2 == 1:
                    # Odd Sweep: Turn RIGHT (-90 degrees) again to complete the inversion
                    self.calculate_turn_target(-math.pi / 2) 
                else:
                    # Even Sweep: Turn LEFT (+90 degrees) again to complete the inversion
                    self.calculate_turn_target(math.pi / 2) 
                    
                self.state = 'TURN_90_2'
                self.get_logger().warn("Offset completed -> TURN_90_2 (Final).")
                cmd.data = "stop"

        elif self.state == 'TURN_90_2':
            # Final 90 degree turn to get back on track
            if not self.is_target_reached():
                cmd.data = self.get_turn_command()
            else:
                self.state = 'FORWARD_SWEEP'
                self.get_logger().warn("Inversion completed -> FORWARD_SWEEP.")
                cmd.data = "forward"

        return cmd


    # ----------------------- MAIN LOGIC (TIMER) ---------------------

    def state_machine(self):
        
        if self.last_scan is None:
            self.cmd_pub.publish(String(data="stop"))
            return

        ranges = np.array(self.last_scan)
        ranges[np.isinf(ranges)] = 10.0
        ranges[np.isnan(ranges)] = 10.0
        center_ranges = np.concatenate([ranges[300:420]]) # 30 degree FOV
        front_min = np.nanmin(center_ranges) 

        if self.state in ['HOME_FORWARD_1', 'HOME_FORWARD_2', 'BRAKING_INIT', 'TURNING_INIT']:
            cmd = self.handle_initialization(front_min)
        else: 
            cmd = self.handle_cleaning(front_min)
                
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CleaningRobot()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()