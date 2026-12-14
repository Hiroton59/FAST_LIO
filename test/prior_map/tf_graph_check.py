"""/tf と /tf_static の親子の組を記録し，TF が二重になっていないかを確かめる．
使い方: python3 tf_graph_check.py 出力.json --ros-args -p use_sim_time:=true   （SIGINT で止めると書き出して判定を表示）
判定：子のフレームごとに親が 1 つだけ，同じ組が /tf と /tf_static の両方に無い．あわせて各トピックを出しているノードを記録する．
"""
import json
import signal
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

out = sys.argv[1]
rclpy.init(args=sys.argv)
n = Node('tf_graph_check')
edges = {'/tf': {}, '/tf_static': {}}


def cb(topic):
    def f(msg):
        for t in msg.transforms:
            k = (t.header.frame_id, t.child_frame_id)
            edges[topic][k] = edges[topic].get(k, 0) + 1
    return f


n.create_subscription(TFMessage, '/tf', cb('/tf'), 100)
n.create_subscription(TFMessage, '/tf_static', cb('/tf_static'),
                      QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE))
pubs = {}


def scan():
    for tp in edges:
        for i in n.get_publishers_info_by_topic(tp):
            pubs.setdefault(tp, set()).add(i.node_name)


n.create_timer(1.0, scan)
stop = [False]
signal.signal(signal.SIGINT, lambda *a: stop.__setitem__(0, True))
while rclpy.ok() and not stop[0]:
    rclpy.spin_once(n, timeout_sec=0.1)
parents = {}
for tp, e in edges.items():
    for (p, c) in e:
        parents.setdefault(c, set()).add(p)
both = set(edges['/tf']) & set(edges['/tf_static'])
dup = {c: sorted(p) for c, p in parents.items() if len(p) > 1}
res = {'tf': {f'{p}->{c}': v for (p, c), v in edges['/tf'].items()},
       'tf_static': {f'{p}->{c}': v for (p, c), v in edges['/tf_static'].items()},
       'publishers': {k: sorted(v) for k, v in pubs.items()},
       'child_with_multiple_parents': dup, 'on_both_topics': sorted(f'{p}->{c}' for p, c in both)}
json.dump(res, open(out, 'w'), indent=1, ensure_ascii=False)
print(json.dumps(res, ensure_ascii=False))
print('TF の二重：' + ('なし' if not dup and not both else f'あり {dup} {sorted(both)}'))
