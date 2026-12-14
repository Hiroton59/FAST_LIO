"""試験用：FAST-LIO が初期位置を待ち始めた（/fast_lio/state が WAITING_POSE になった）時刻から，
bag の時刻（sim time）で delay 秒後に /fast_lio/initial_pose を 1 回送る．
使い方: python3 pose_sender.py --ros-args -p use_sim_time:=true -p delay:=1.0 -p pose:="[x,y,z,roll,pitch,yaw_deg]"
姿勢は FAST-LIO の localization.initial_pose と同じ定義（map 座標系での base_link，R = Rz·Ry·Rx）．
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from scipy.spatial.transform import Rotation as R


class Sender(Node):
    def __init__(self):
        super().__init__('pose_sender')
        self.delay = self.declare_parameter('delay', 0.0).value
        self.pose = list(self.declare_parameter('pose', [0.0] * 6).value)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/fast_lio/initial_pose', 5)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/fast_lio/state', self.cb, qos)
        self.t_ready = None
        self.sent = False
        self.timer = self.create_timer(0.005, self.tick)   # sim time で 5 ms ごと

    def cb(self, m):
        if m.data == 'WAITING_POSE' and self.t_ready is None:
            self.t_ready = self.get_clock().now()
            self.get_logger().info(f'WAITING_POSE at {self.t_ready.nanoseconds * 1e-9:.3f}')
            self.tick()

    def tick(self):
        if self.sent or self.t_ready is None:
            return
        now = self.get_clock().now()
        if (now - self.t_ready).nanoseconds * 1e-9 + 1e-9 < self.delay:
            return
        x, y, z, r, p, yw = self.pose
        q = R.from_euler('ZYX', [yw, p, r], degrees=True).as_quat()
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = now.to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = x, y, z
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y,
         m.pose.pose.orientation.z, m.pose.pose.orientation.w) = q
        self.pub.publish(m)
        self.sent = True
        self.get_logger().info(f'sent at {now.nanoseconds * 1e-9:.3f} '
                               f'({(now - self.t_ready).nanoseconds * 1e-9:.3f} s after WAITING_POSE)')


def main():
    rclpy.init()
    n = Sender()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
