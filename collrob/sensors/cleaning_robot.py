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

def front_wall_normal(ranges, angles, max_range=3.0):
    """
    Angle [rad] of the normal of the wall in front, in the robot frame (0 = facing it squarely), from a line fitted to
    the beams within +-35 deg; None if the beams do not lie on one straight wall.
    """
    sel = (np.abs(angles) < math.radians(35)) & np.isfinite(ranges) & (ranges < max_range)
    if np.count_nonzero(sel) < 20:
        return None
    x, y = ranges[sel] * np.cos(angles[sel]), ranges[sel] * np.sin(angles[sel])
    near = np.abs(x - np.median(x)) < 0.4          # the wall ahead only, not a side wall at the edge of the sector
    if np.count_nonzero(near) < 20:
        return None
    x, y = x[near], y[near]
    pts = np.stack([x - x.mean(), y - y.mean()])
    vals, vecs = np.linalg.eigh(pts @ pts.T)
    if math.sqrt(vals[0] / len(x)) > 0.02:      # not a single straight wall (corner, obstacle)
        return None
    t = math.atan2(vecs[1, 1], vecs[0, 1])                      # direction of the wall line
    psi = math.atan2(math.sin(t - math.pi / 2), math.cos(t - math.pi / 2))
    if abs(psi) > math.pi / 2:                                   # take the normal that points ahead
        psi = math.atan2(math.sin(psi + math.pi), math.cos(psi + math.pi))
    return psi


def wall_ahead(ranges, angles, max_range=1.0, min_width=0.9):
    """True if the obstacle ahead (+-60 deg, closer than max_range) is wider than min_width: a wall, not a box."""
    sel = (np.abs(angles) < math.radians(60)) & np.isfinite(ranges) & (ranges < max_range)
    if np.count_nonzero(sel) < 10:
        return False
    y = ranges[sel] * np.sin(angles[sel])
    return float(y.max() - y.min()) > min_width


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
        self.yaw_offset = 0.0               # correction of the odometry heading, measured on the walls
        self.scan_angles = None
        self.align_start = self.get_clock().now()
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
        self.yaw = self.normalize_angle(yaw + self.yaw_offset)
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def scan_callback(self, msg):
        self.last_scan = np.array(msg.ranges)
        self.scan_angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))

    def correct_heading_on_wall(self, max_range=3.0, gain=1.0):
        """
        Facing a wall of the (rectangular) room, the true heading is the nearest multiple of 90 deg minus the angle
        of the wall normal seen by the lidar. Resetting the odometry heading here removes its drift.
        """
        if self.last_scan is None or self.scan_angles is None:
            return
        r = np.array(self.last_scan, dtype=float)
        r[~np.isfinite(r)] = np.inf
        psi = front_wall_normal(r, self.scan_angles, max_range)
        if psi is None:
            return
        cardinal = round(self.yaw / (math.pi / 2)) * (math.pi / 2)
        delta = self.normalize_angle(cardinal - psi - self.yaw)
        if abs(delta) < math.radians(20):                       # ignore implausible fits
            self.yaw_offset += gain * delta
            self.yaw = self.normalize_angle(self.yaw + gain * delta)
            if gain == 1.0:
                self.get_logger().info(f'Heading corrected on the wall by {math.degrees(delta):+.1f} deg')

    # ----------------------- METHODS -------------------------

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))
    
    def calculate_turn_target(self, angle_in_rad):
        # absolute targets (multiples of 90 deg): turn errors no longer add up from one strip to the next
        new_target = round((self.yaw + angle_in_rad) / (math.pi / 2)) * (math.pi / 2)
        self.target_yaw = self.normalize_angle(new_target)
        self.target_initialized = True
        
        self.get_logger().info(f"Target {angle_in_rad:.2f} rad calculated. New Target: {self.target_yaw:.2f} rad")

    def is_target_reached(self):
        error = self.normalize_angle(self.target_yaw - self.yaw)
        TURNING_ERROR_THRESHOLD = 0.03
        return abs(error) <= TURNING_ERROR_THRESHOLD
    
    def get_turn_command(self):
        error = self.normalize_angle(self.target_yaw - self.yaw)
        SLOW_TURN_THRESHOLD = 0.2     
        
        if abs(error) > SLOW_TURN_THRESHOLD:
            return "left" if error > 0 else "right" 
        else:
            return "turn_slow_left" if error > 0 else "turn_slow_right"

    def hold_heading(self):
        """
        Drive straight while keeping the heading of the current strip. The wall ahead (up to 8 m) is measured on every
        cycle and pulls the heading estimate towards it: wheel slip makes the odometry over-rotate by a few percent in
        every turn, so the odometry alone would bend the strips.
        """
        self.correct_heading_on_wall(max_range=8.0, gain=0.5)
        error = self.normalize_angle(self.target_yaw - self.yaw)
        if error > 0.012:
            return "trim_left"
        if error < -0.012:
            return "trim_right"
        return "forward"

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
            if time_elapsed < 0.6: 
                cmd.data = "stop"
            else:
                self.correct_heading_on_wall()
                self.calculate_turn_target(math.pi / 2 if self.num_walls == 1 else math.pi)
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
                cmd.data = self.hold_heading()
        
        elif self.state == 'BRAKING':
            time_elapsed = (current_time - self.braking_start_time).nanoseconds / 1e9
            if time_elapsed < 0.6: 
                cmd.data = "stop"
            else:
                self.correct_heading_on_wall()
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
            
            r = np.array(self.last_scan, dtype=float); r[~np.isfinite(r)] = np.inf
            if front_min < self.min_dist and wall_ahead(r, self.scan_angles):
                # a wall where the next strip should be: the room is done
                self.state = 'DONE'
                self.get_logger().warn('Side wall reached: cleaning completed.')
                cmd.data = "stop"
            elif front_min < self.min_dist:
                # an obstacle (not a wall) in the way of the offset: start the next strip from here
                self.calculate_turn_target(-math.pi / 2 if self.sweep_count % 2 == 1 else math.pi / 2)
                self.state = 'TURN_90_2'
                cmd.data = "stop"
            elif distance_travelled < self.robot_width:
                cmd.data = self.hold_heading()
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
                self.state = 'ALIGN'
                self.align_start = current_time
                cmd.data = "stop"

        elif self.state == 'ALIGN':
            # turns in place overshoot by a few degrees: square up on the far wall before the strip
            r = np.array(self.last_scan, dtype=float); r[~np.isfinite(r)] = np.inf
            psi = front_wall_normal(r, self.scan_angles, max_range=8.0)
            waited = (current_time - self.align_start).nanoseconds / 1e9
            if psi is None or abs(psi) < math.radians(0.7) or waited > 3.0:
                if psi is not None and abs(psi) < math.radians(5):
                    self.correct_heading_on_wall(max_range=8.0)
                self.state = 'FORWARD_SWEEP'
                self.get_logger().warn("Inversion completed -> FORWARD_SWEEP.")
                cmd.data = "forward"
            else:
                cmd.data = "turn_fine_left" if psi > 0 else "turn_fine_right"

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

        if self.state == 'DONE':
            cmd = String(data="stop")
        elif self.state in ['HOME_FORWARD_1', 'HOME_FORWARD_2', 'BRAKING_INIT', 'TURNING_INIT']:
            cmd = self.handle_initialization(front_min)
        else: 
            cmd = self.handle_cleaning(front_min)
                
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = CleaningRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():   # errors after Ctrl-C / launch shutdown are expected: exit quietly
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()