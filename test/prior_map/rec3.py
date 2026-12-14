"""段階 3 の記録：/Odometry（姿勢，twist，共分散），/localization/odom（姿勢，twist），/fast_lio/health．
終了時（SIGINT）に 出力.npz に書く．使い方: python3 rec3.py 出力.npz --ros-args -p use_sim_time:=true
"""
import sys
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from fast_lio.msg import Health


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def row(m):
    p, q, l, a = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
    return [st(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w, l.x, l.y, l.z, a.x, a.y, a.z]


class Rec(Node):
    def __init__(self):
        super().__init__('rec3')
        self.fl, self.flc, self.flt, self.loc, self.h = [], [], [], [], []
        self.create_subscription(Odometry, '/Odometry', self.cb_fl, 100)
        self.create_subscription(Odometry, '/localization/odom', lambda m: self.loc.append(row(m)), 100)
        self.create_subscription(Health, '/fast_lio/health', lambda m: self.h.append(
            [st(m.header), m.effct_feat_num, m.res_mean_last, m.points_down, m.speed, m.proc_ms]), 100)

    def cb_fl(self, m):
        self.fl.append(row(m)); self.flc.append(list(m.pose.covariance)); self.flt.append(list(m.twist.covariance))


def main():
    rclpy.init(args=sys.argv)
    n = Rec()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    np.savez(sys.argv[1], fl=np.array(n.fl), fl_cov=np.array(n.flc), fl_twist_cov=np.array(n.flt),
             loc=np.array(n.loc), health=np.array(n.h))
    print(f'saved /Odometry {len(n.fl)}, /localization/odom {len(n.loc)}, health {len(n.h)}')


if __name__ == '__main__':
    main()
