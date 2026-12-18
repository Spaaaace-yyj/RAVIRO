"""Read-only consumer for the ROS integration runner, never commands a vehicle."""
import math
import time
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('raviro_observer')
est, truth, logs = {}, {}, []


def record(msg, dst):
    p = msg.pose.pose.position
    assert all(math.isfinite(x) for x in (p.x, p.y, p.z, *msg.pose.covariance))
    stamp = msg.header.stamp
    dst[stamp.sec * 10**9 + stamp.nanosec] = (p.x, p.y, p.z)


node.create_subscription(Odometry, '/raviro/odometry', lambda m: record(m, est), 100)
node.create_subscription(Odometry, '/ground_truth/odometry',
                         lambda m: record(m, truth), qos_profile_sensor_data)
node.create_subscription(String, '/raviro/status', lambda m: logs.append(m.data), 100)
start = time.monotonic()
while time.monotonic() - start < 19:
    rclpy.spin_once(node, timeout_sec=.1)
print('status', logs[-1:] or 'none', 'odometry', len(est), 'reference', len(truth))
pairs = []
for t, p in est.items():
    u = min(truth, key=lambda u: abs(t-u))
    if abs(t-u) <= 11000000:
        pairs.append((t, p, truth[u]))
assert len(pairs) >= 20
_, p0, q0 = pairs[0]
errors = [math.dist([v-b for v,b in zip(p,p0)], [v-b for v,b in zip(q,q0)])
          for _,p,q in pairs]
travel = max(math.dist(q,q0) for _,p,q in pairs)
print('pairs', len(pairs), 'travel', travel, 'relative RMSE',
      math.sqrt(sum(x*x for x in errors)/len(errors)), 'peak', max(errors))
assert any('scale=1' in s and 'planes=0 ' not in s and 'stereo=0 ' not in s for s in logs)
assert travel > .25 and max(errors) < 1.0
