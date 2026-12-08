#!/usr/bin/env python3
"""Logs model poses from Gazebo (bridged Pose_V -> TFMessage) at 10 Hz of sim time: t,name,x,y,yaw."""
import math, sys, rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from rosgraph_msgs.msg import Clock

class L(Node):
    def __init__(self, topic, out, prefix):
        super().__init__('pose_logger')
        self.f = open(out, 'w'); self.f.write('t,name,x,y,yaw\n')
        self.prefix = prefix; self.last = {}; self.t_last = -1.0
        self.sim_t = None
        self.create_subscription(TFMessage, topic, self.cb, 50)
        self.create_subscription(Clock, '/clock', self.clk, 50)
    def clk(self, m):
        self.sim_t = m.clock.sec + m.clock.nanosec * 1e-9
    def cb(self, m):
        if not m.transforms: return
        if self.sim_t is None: return
        t = self.sim_t
        for tr in m.transforms:
            n = tr.child_frame_id
            if self.prefix in n and '::' not in n and '/' not in n:
                q = tr.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.last[n] = (tr.transform.translation.x, tr.transform.translation.y, yaw)
        if t - self.t_last >= 0.1:
            self.t_last = t
            for n, (x, y, yaw) in self.last.items():
                self.f.write(f'{t:.2f},{n},{x:.4f},{y:.4f},{yaw:.4f}\n')
            self.f.flush()

rclpy.init(); n = L(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'robot')
try: rclpy.spin(n)
except Exception: pass
