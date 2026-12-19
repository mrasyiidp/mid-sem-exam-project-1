#!/usr/bin/env python3
"""Odometri dari encoder KY-040 (disimulasikan dari putaran roda Gazebo -> tick terkuantisasi).
Heading difusikan dengan yaw IMU (complementary filter). Publish /odom, TF odom->base_link, /odom_path."""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class EncoderOdometry(Node):
    def __init__(self):
        super().__init__('encoder_odometry')
        self.declare_parameter('wheel_radius', 0.034)
        self.declare_parameter('wheel_separation', 0.149)
        self.declare_parameter('encoder_ppr', 20.0)        # KY-040: 20 pulse / putaran
        self.declare_parameter('quadrature', 4.0)          # decoding x4 -> 80 count / putaran
        self.declare_parameter('gear_ratio', 1.0)          # 1.0 = encoder di poros roda
        self.declare_parameter('imu_weight', 0.02)         # bobot koreksi yaw IMU per update
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')

        g = lambda n: self.get_parameter(n).value
        self.r = g('wheel_radius')
        self.sep = g('wheel_separation')
        self.cpr = g('encoder_ppr') * g('quadrature') * g('gear_ratio')   # count per putaran roda
        self.w_imu = g('imu_weight')
        self.lj, self.rj = g('left_joint'), g('right_joint')

        self.x = self.y = self.yaw = 0.0
        self.last_ticks = None
        self.last_t = None
        self.imu0 = None
        self.imu_yaw = None
        self.last_path_xy = (0.0, 0.0)

        self.tf_br = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.path_pub = self.create_publisher(Path, '/odom_path', 10)
        self.tick_pub = self.create_publisher(Int32MultiArray, '/encoder/ticks', 10)
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_subscription(JointState, '/joint_states', self.on_joint, 50)
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.get_logger().info(f'Encoder odometry: {self.cpr:.0f} count/putaran roda')

    def on_imu(self, m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.imu0 is None:
            self.imu0 = yaw
        self.imu_yaw = wrap(yaw - self.imu0)

    def on_joint(self, m):
        try:
            il, ir = m.name.index(self.lj), m.name.index(self.rj)
        except ValueError:
            return
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if self.last_t is not None and (t - self.last_t) < 0.02:      # batasi 50 Hz
            return
        k = self.cpr / (2.0 * math.pi)
        tl = int(math.floor(m.position[il] * k))                      # kuantisasi encoder
        tr = int(math.floor(m.position[ir] * k))
        if self.last_ticks is None:
            self.last_ticks, self.last_t = (tl, tr), t
            return
        dt = t - self.last_t
        dl = (tl - self.last_ticks[0]) / self.cpr * 2 * math.pi * self.r
        dr = (tr - self.last_ticks[1]) / self.cpr * 2 * math.pi * self.r
        self.last_ticks, self.last_t = (tl, tr), t

        ds = 0.5 * (dl + dr)
        dth = (dr - dl) / self.sep
        yaw_pred = self.yaw + dth
        if self.imu_yaw is not None:
            yaw_pred += self.w_imu * wrap(self.imu_yaw - yaw_pred)
        self.yaw = wrap(yaw_pred)
        self.x += ds * math.cos(self.yaw)
        self.y += ds * math.sin(self.yaw)

        stamp = now.to_msg()
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)

        tfm = TransformStamped()
        tfm.header.stamp = stamp
        tfm.header.frame_id = 'odom'
        tfm.child_frame_id = 'base_link'
        tfm.transform.translation.x = self.x
        tfm.transform.translation.y = self.y
        tfm.transform.rotation.z = qz
        tfm.transform.rotation.w = qw
        self.tf_br.sendTransform(tfm)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'odom'
        od.child_frame_id = 'base_link'
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw
        if dt > 0:
            od.twist.twist.linear.x = ds / dt
            od.twist.twist.angular.z = dth / dt
        self.odom_pub.publish(od)

        tk = Int32MultiArray()
        tk.data = [tl, tr]
        self.tick_pub.publish(tk)

        if math.hypot(self.x - self.last_path_xy[0], self.y - self.last_path_xy[1]) > 0.03:
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = 'odom'
            ps.pose = od.pose.pose
            self.path.poses.append(ps)
            if len(self.path.poses) > 4000:
                self.path.poses.pop(0)
            self.path.header.stamp = stamp
            self.path_pub.publish(self.path)
            self.last_path_xy = (self.x, self.y)


def main():
    rclpy.init()
    node = EncoderOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
