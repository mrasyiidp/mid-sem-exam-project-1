#!/usr/bin/env python3
"""Navigasi autonomous: ikuti rute (odometri encoder), kamera menggeser waypoint gerbang, capture tanpa berhenti,
validasi finish dengan kamera, berhenti di area biru start."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, String

from pj1_control import field_layout as L
from pj1_control.nav_core import NavCore, to_odom_frame


class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')
        for n, v in (('v_max', 0.18), ('w_max', 1.2), ('k_heading', 1.8), ('lookahead', 0.15),
                     ('k_gyro', 0.3), ('start_delay', 3.0)):
            self.declare_parameter(n, v)
        g = lambda n: self.get_parameter(n).value

        wps = [to_odom_frame(p) for p in L.WAYPOINTS + [(L.START[0], L.START[1])]]
        boxes = (to_odom_frame(L.BOX_BLUE), to_odom_frame(L.BOX_GREEN))
        self.core = NavCore(wps, boxes, v_max=g('v_max'), w_max=g('w_max'), k_heading=g('k_heading'),
                            lookahead=g('lookahead'), k_gyro=g('k_gyro'))
        self.start_delay = g('start_delay')
        self.pose = None
        self.gyro_z = 0.0
        self.t0 = None
        self.state = 'WAIT'
        self.last_idx = -1
        self.last_phase = None
        self.hist = []
        self.recover_until = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)
        self.phase_pub = self.create_publisher(String, '/nav/phase', 10)
        self.req_pub = self.create_publisher(String, '/capture/request', 10)
        self.tgt_pub = self.create_publisher(Float32MultiArray, '/capture/targets', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(Float32MultiArray, '/vision/detections', self.on_dets, 10)
        self.create_timer(0.05, self.step)
        self.create_timer(0.5, self.slow)
        self.get_logger().info(f'Navigator siap: {len(wps)} waypoint, menunggu odometri...')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, 2.0 * math.atan2(q.z, q.w))

    def on_imu(self, m):
        self.gyro_z = m.angular_velocity.z

    def on_dets(self, m):
        if self.pose is None or self.state == 'DONE':
            return
        d = m.data
        dets = [(int(d[i]), d[i + 1], d[i + 2], d[i + 3]) for i in range(0, len(d) - 3, 4)]
        self.core.observe(self.pose, dets, self.now())
        for name in self.core.requests:
            self.req_pub.publish(String(data=name))
            self.get_logger().info(f'Capture {name.upper()} (sambil berjalan, tanpa berhenti)')
        self.core.requests.clear()

    def slow(self):
        self.phase_pub.publish(String(data=self.core.phase))
        p = Path()
        p.header.frame_id = 'odom'
        p.header.stamp = self.get_clock().now().to_msg()
        for x, y in [(0.0, 0.0)] + [tuple(w) for w in self.core.eff]:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.plan_pub.publish(p)

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd_pub.publish(t)

    def step(self):
        now = self.now()
        if self.core.phase != self.last_phase:
            self.last_phase = self.core.phase
            self.phase_pub.publish(String(data=self.last_phase))
        if self.state == 'WAIT':
            if self.pose is None:
                return
            if self.t0 is None:
                self.t0 = now
            self.send(0.0, 0.0)
            if now - self.t0 >= self.start_delay:
                self.state = 'RUN'
                self.get_logger().info('MULAI autonomous')
            return
        if self.state == 'DONE':
            self.send(0.0, 0.0)
            return
        if now < self.recover_until:
            self.send(-0.10, 0.0)
            return
        if self.core.phase == 'capture':
            self.tgt_pub.publish(Float32MultiArray(data=[float(t) for t in self.core.box_targets(self.pose)]))
        v, w = self.core.command(self.pose, self.gyro_z, now)
        x, y, _ = self.pose
        self.hist.append((now, x, y, v))
        self.hist = [h for h in self.hist if now - h[0] <= 2.0]
        if self.hist[0][0] <= now - 1.6 and all(h[3] > 0.04 for h in self.hist):
            if math.hypot(x - self.hist[0][1], y - self.hist[0][2]) < 0.02:
                self.recover_until = now + 1.2
                self.hist = []
                self.get_logger().warn('Tersangkut! mundur sebentar')
                return
        if self.core.f.idx != self.last_idx:
            self.last_idx = self.core.f.idx
            self.get_logger().info(f'Menuju waypoint {self.last_idx + 1}/{len(self.core.eff)}  fase={self.core.phase}')
        if self.core.f.done:
            self.state = 'DONE'
            self.send(0.0, 0.0)
            self.get_logger().info('SELESAI: robot berhenti di area biru start.')
            return
        self.send(v, w)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.send(0.0, 0.0)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
