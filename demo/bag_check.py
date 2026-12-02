"""Print what happened right after the hand-over in a recorded flight.
Usage: python3 bag_check.py ~/real_flight_1 [cf231]"""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

bag = sys.argv[1]
cf = sys.argv[2] if len(sys.argv) > 2 else 'cf231'
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
odom, cmd = [], []
while r.has_next():
    topic, data, t = r.read_next()
    t *= 1e-9
    if topic == f'/{cf}/odom':
        m = deserialize_message(data, Odometry)
        q, p, v = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist.linear
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2)))
        pitch = math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))
        yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        odom.append((t, p.x, p.y, p.z, v.x, v.y, v.z, roll, pitch, yaw))
    elif topic == f'/{cf}/cmd_vel_legacy':
        m = deserialize_message(data, Twist)
        cmd.append((t, m.linear.x, m.linear.y, m.angular.z, m.linear.z))

print(f'odom msgs: {len(odom)}, cmd msgs: {len(cmd)}')
if not cmd:
    sys.exit('no cmd_vel_legacy in this bag')
t0 = cmd[0][0]
print('t(s)   z(m)   vz    roll  pitch   yaw | cmd_pitch cmd_roll yawrate thrust')
ci = 0
for o in odom:
    if o[0] < t0 - 0.3 or o[0] > t0 + 1.0:
        continue
    while ci + 1 < len(cmd) and cmd[ci + 1][0] <= o[0]:
        ci += 1
    c = cmd[ci] if cmd[ci][0] <= o[0] else None
    cs = (f'{c[1]:8.2f} {c[2]:8.2f} {c[3]:7.1f} {c[4]:7.0f}' if c else '   (not yet)')
    print(f'{o[0]-t0:5.2f} {o[3]:6.3f} {o[6]:5.2f} {o[7]:6.1f} {o[8]:6.1f} {o[9]:6.1f} | {cs}')
