"""/Odometry を CSV に，/cloud_registered を間引いて npy に保存する．"""
import sys, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2

class Rec(Node):
    def __init__(self, out):
        super().__init__('recorder')
        self.out = out; self.odom = []; self.pts = []; self.n = 0
        q = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Odometry, '/Odometry', self.cb_o, q)
        self.create_subscription(PointCloud2, '/cloud_registered', self.cb_c, q)
    def cb_o(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.odom.append([t, p.x, p.y, p.z, o.x, o.y, o.z, o.w])
    def cb_c(self, m):
        self.n += 1
        if self.n % 3: return
        a = pc2.read_points_numpy(m, field_names=('x', 'y', 'z'))
        self.pts.append(a[::4].astype(np.float32))
    def save(self):
        np.savetxt(self.out + '_odom.csv', np.array(self.odom), fmt='%.9f', delimiter=',')
        if self.pts: np.save(self.out + '_cloud.npy', np.concatenate(self.pts))
        print('saved', len(self.odom), 'poses', flush=True)

rclpy.init(); r = Rec(sys.argv[1])
try: rclpy.spin(r)
except (KeyboardInterrupt, Exception): pass
r.save()
