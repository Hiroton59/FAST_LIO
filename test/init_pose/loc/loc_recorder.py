"""自己位置推定の出力を sim 時刻つきで記録する．status, inlier_ratio, map→odom TF, /Odometry, /livox 受信数"""
import sys, json, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String, Float32
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
class Rec(Node):
    def __init__(self, out):
        super().__init__('loc_recorder'); self.out = out
        self.status = []; self.inl = []; self.tf = []; self.odom = []; self.loc = []
        q = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)
        now = lambda: self.get_clock().now().nanoseconds * 1e-9
        self.now = now
        self.create_subscription(String, '/localization/status', lambda m: self.status.append((now(), m.data)) if not self.status or self.status[-1][1] != m.data else None, q)
        self.create_subscription(Float32, '/localization/inlier_ratio', lambda m: self.inl.append((now(), m.data)) if not self.inl or self.inl[-1][1] != m.data else None, q)
        self.create_subscription(TFMessage, '/tf', self.cb_tf, q)
        self.create_subscription(Odometry, '/Odometry', lambda m: self.odom.append(self.pose(m)), q)
        self.create_subscription(Odometry, '/localization/odom', lambda m: self.loc.append(self.pose(m)), q)
    def pose(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        return (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, o.x, o.y, o.z, o.w)
    def cb_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                p, o = t.transform.translation, t.transform.rotation
                self.tf.append((self.now(), p.x, p.y, p.z, o.x, o.y, o.z, o.w))
    def save(self):
        json.dump(dict(status=self.status, inlier=self.inl, tf=self.tf[::5], odom=self.odom, loc=self.loc), open(self.out, 'w'))
rclpy.init(); r = Rec(sys.argv[1])
try: rclpy.spin(r)
except (KeyboardInterrupt, Exception): pass
r.save(); print('saved', len(r.status), len(r.inl), len(r.tf), len(r.odom), flush=True)
