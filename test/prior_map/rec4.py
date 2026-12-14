"""段階 4 の記録と外乱．終了時（SIGINT）に 出力.npz に書く．
記録：/localization/odom（姿勢，twist），/localization/status（受け取った sim time と値），/fast_lio/health，
      TF map→body（/tf の stamp と受け取った sim time），/odom_base（あれば），/fast_lio/initial_pose（送られた姿勢）．
外乱（inject_t > 0 のとき）：bag の開始からの sim time が inject_t になったら，今の /localization/odom の姿勢を
      base_link の x 方向に inject_dx [m] ずらし，yaw を inject_dyaw_deg 回した姿勢を /fast_lio/initial_pose に 1 回送る．
使い方: python3 rec4.py 出力.npz --ros-args -p use_sim_time:=true [-p inject_t:=20.0 -p inject_dx:=0.5 -p inject_dyaw_deg:=15.0]
"""
import math
import sys
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_msgs.msg import TFMessage
from fast_lio.msg import Health
from scipy.spatial.transform import Rotation as R

BAG_START = 1796210110.73   # bag 2 の開始


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def row(m):
    p, q, l, a = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
    return [st(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w, l.x, l.y, l.z, a.x, a.y, a.z]


class Rec(Node):
    def __init__(self):
        super().__init__('rec4')
        self.inject_t = self.declare_parameter('inject_t', 0.0).value
        self.inject_dx = self.declare_parameter('inject_dx', 0.5).value
        self.inject_dyaw = self.declare_parameter('inject_dyaw_deg', 15.0).value
        self.loc, self.h, self.status, self.tf, self.ob, self.ip = [], [], [], [], [], []
        self.last_status = None
        self.injected = None
        self.create_subscription(Odometry, '/localization/odom', self.cb_loc, 100)
        self.create_subscription(Odometry, '/odom_base', lambda m: self.ob.append(row(m) + [self.now()]), 100)
        self.create_subscription(String, '/localization/status', self.cb_status, 50)
        self.create_subscription(TFMessage, '/tf', self.cb_tf, 200)
        self.create_subscription(Health, '/fast_lio/health', lambda m: self.h.append(
            [st(m.header), m.effct_feat_num, m.res_mean_last, m.points_down, m.speed, m.proc_ms]), 100)
        self.create_subscription(PoseWithCovarianceStamped, '/fast_lio/initial_pose', self.cb_ip, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/fast_lio/initial_pose', 5)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb_status(self, m):
        t = self.now()
        self.status.append([t, {'OK': 0, 'DEGRADED': 1, 'LOST': 2}.get(m.data, -1)])
        if m.data != self.last_status:
            self.get_logger().info(f'status {self.last_status} -> {m.data} at {t - BAG_START:.2f} s')
            self.last_status = m.data

    def cb_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'body':
                self.tf.append([st(t.header), self.now()])

    def cb_ip(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.ip.append([self.now(), p.x, p.y, p.z, q.x, q.y, q.z, q.w])

    def cb_loc(self, m):
        self.loc.append(row(m))
        t = st(m.header)
        if self.inject_t > 0 and self.injected is None and t - BAG_START >= self.inject_t:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            Rm = R.from_quat([q.x, q.y, q.z, q.w])
            pos = np.array([p.x, p.y, p.z]) + Rm.apply([self.inject_dx, 0.0, 0.0])
            q2 = (R.from_euler('z', self.inject_dyaw, degrees=True) * Rm).as_quat()
            o = PoseWithCovarianceStamped()
            o.header.frame_id = 'map'
            o.header.stamp = m.header.stamp
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = pos
            (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
             o.pose.pose.orientation.z, o.pose.pose.orientation.w) = q2
            self.pub.publish(o)
            self.injected = t
            self.get_logger().info(f'injected wrong pose at {t - BAG_START:.2f} s: +{self.inject_dx} m, '
                                   f'+{self.inject_dyaw} deg -> ({pos[0]:.3f}, {pos[1]:.3f})')


def main():
    rclpy.init(args=sys.argv)
    n = Rec()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    np.savez(sys.argv[1], loc=np.array(n.loc), health=np.array(n.h), status=np.array(n.status),
             tf=np.array(n.tf), odom_base=np.array(n.ob), initial_pose=np.array(n.ip),
             injected=np.array([n.injected if n.injected else 0.0]))
    print(f'saved loc {len(n.loc)}, status {len(n.status)}, tf {len(n.tf)}, odom_base {len(n.ob)}, '
          f'initial_pose {len(n.ip)}')


if __name__ == '__main__':
    main()
