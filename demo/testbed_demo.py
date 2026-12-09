#!/usr/bin/env python3
"""
Testbed demo: a feedback controller that runs on Crazyswarm2's simulator
(with the testbed patch) and on a real Crazyflie, unchanged.

Every 10 ms it reads the drone's state from <cf>/odom, computes tilt and
thrust, and sends them on <cf>/cmd_vel_legacy. The built-in commander is
used only to take off before and to land after.

Run (with the Crazyswarm2 server already running):
  python3 testbed_demo.py --mode angle --scenario step
  python3 testbed_demo.py --mode rate  --scenario circle

--mode must match flightmode.stabModeRoll / stabModePitch in crazyflies.yaml
(1 = angle, 0 = rate). The server prints the mode it is using at startup.

Conventions on cmd_vel_legacy (same as the real-drone server):
  linear.x  = pitch, deg (angle mode) or deg/s (rate mode). + moves the drone +x
  linear.y  = roll,  deg (angle mode) or deg/s (rate mode). + moves the drone -y
  angular.z = yaw rate, deg/s. + turns the drone clockwise (seen from above)
  linear.z  = thrust, raw firmware units 0-60000
"""

import argparse
import math


# ---------------------------------------------------------------------------
# The "student" part: a plain Python controller, no ROS inside.
# ---------------------------------------------------------------------------
class StudentController:
    """Cascaded PD position controller with an integral term on height.

    angle mode: outputs desired roll/pitch angles; the firmware holds them.
    rate mode:  the firmware no longer holds the angle, so this controller
                adds its own attitude loop and outputs roll/pitch rates.
    """

    def __init__(self, mode, hover_thrust, max_tilt=15.0):
        self.mode = mode
        self.hover_thrust = hover_thrust
        # height loop (thrust units per m, per m/s, per m*s)
        self.kz, self.kvz, self.kiz = 25000.0, 12000.0, 15000.0
        # horizontal loop (deg of tilt per m, per m/s)
        self.kxy, self.kvxy = 12.0, 8.0
        self.max_tilt = max_tilt  # deg
        # attitude loop for rate mode (deg/s per deg of angle error)
        self.katt = 6.0
        # yaw hold (deg/s per deg)
        self.kyaw = 2.0
        self.iz = 0.0

    def reset(self):
        self.iz = 0.0

    def update(self, state, ref, dt, ref_vel=(0.0, 0.0, 0.0)):
        """state: dict with pos, vel (m, m/s, world), roll, pitch, yaw (deg).
        ref: (x, y, z) in m, ref_vel: its velocity in m/s.
        Returns (lin_x, lin_y, yaw_rate, thrust)."""
        x, y, z = state['pos']
        vx = state['vel'][0] - ref_vel[0]
        vy = state['vel'][1] - ref_vel[1]
        vz = state['vel'][2] - ref_vel[2]

        # height -> thrust
        ez = ref[2] - z
        self.iz = max(-1.0, min(1.0, self.iz + ez * dt))
        thrust = self.hover_thrust + self.kz * ez - self.kvz * vz + self.kiz * self.iz

        # horizontal position -> desired tilt
        clamp = lambda v: max(-self.max_tilt, min(self.max_tilt, v))  # noqa: E731
        pitch_des = clamp(self.kxy * (ref[0] - x) - self.kvxy * vx)    # +pitch -> +x
        roll_des = clamp(-(self.kxy * (ref[1] - y) - self.kvxy * vy))  # +roll  -> -y

        if self.mode == 'angle':
            lin_x, lin_y = pitch_des, roll_des
        else:
            lin_x = self.katt * (pitch_des - state['pitch'])
            lin_y = self.katt * (roll_des - state['roll'])

        yaw_rate = self.kyaw * state['yaw']  # + is clockwise, so this holds yaw at 0
        return lin_x, lin_y, yaw_rate, thrust


def reference(scenario, tau, start):
    """Reference position (m) and velocity (m/s) at time tau (s) after control starts."""
    x0, y0, _ = start
    still = (0.0, 0.0, 0.0)
    if scenario == 'hover':
        return (x0, y0, 0.5), still
    if scenario == 'step':
        # hold, then step 0.3 m forward and 0.2 m up, then back
        if tau < 3.0:
            return (x0, y0, 0.5), still
        if tau < 9.0:
            return (x0 + 0.3, y0, 0.7), still
        return (x0, y0, 0.5), still
    if scenario == 'circle':
        # circle of radius 0.3 m, one lap every 8 s, at 0.5 m.
        # The radius grows over the first 2 s, so the drone starts on the circle.
        w = 2 * math.pi / 8.0
        r = 0.3 * min(1.0, tau / 2.0)
        dr = 0.3 / 2.0 if tau < 2.0 else 0.0
        c, s = math.cos(w * tau), math.sin(w * tau)
        pos = (x0 + r * c - r, y0 + r * s, 0.5)
        vel = (dr * c - r * w * s - dr, dr * s + r * w * c, 0.0)
        return pos, vel
    raise ValueError(scenario)


def euler_deg(qw, qx, qy, qz):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


# ---------------------------------------------------------------------------
# The ROS part: talks to Crazyswarm2. Same for simulator and real drone.
# ---------------------------------------------------------------------------
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from crazyflie_interfaces.srv import Arm, Takeoff, Land, NotifySetpointsStop
    from crazyflie_interfaces.msg import Position

    ap = argparse.ArgumentParser()
    ap.add_argument('--cf', default='cf231')
    ap.add_argument('--mode', choices=['angle', 'rate'], required=True)
    ap.add_argument('--scenario', choices=['hover', 'step', 'circle'], default='step')
    ap.add_argument('--duration', type=float, default=14.0, help='seconds under our control')
    ap.add_argument('--hover-thrust', type=float, default=49100.0,
                    help='simulator: ~49100. Real drone: measure it (e.g. ~28000)')
    ap.add_argument('--height', type=float, default=0.5)
    ap.add_argument('--onboard', action='store_true',
                    help='send the reference to the drone\'s own position controller '
                         '(cmd_position) instead of running the student controller')
    ap.add_argument('--real', action='store_true',
                    help='real drone: wall-clock time, arm before take-off, disarm after landing')
    ap.add_argument('--max-tilt', type=float, default=15.0,
                    help='largest tilt the controller may command, deg (use ~8 on the real drone)')
    # safety box around the start point: leaving it makes the drone land
    ap.add_argument('--max-dist', type=float, default=1.0, help='m from start, horizontally')
    ap.add_argument('--max-height', type=float, default=1.2, help='m')
    ap.add_argument('--max-angle', type=float, default=30.0, help='deg, measured roll or pitch')
    args, ros_args = ap.parse_known_args()

    from rclpy.parameter import Parameter
    rclpy.init(args=ros_args)
    overrides = [] if args.real else [Parameter('use_sim_time', Parameter.Type.BOOL, True)]
    node = Node('testbed_demo', parameter_overrides=overrides)
    log = node.get_logger()

    cmd_pub = node.create_publisher(Twist, f'{args.cf}/cmd_vel_legacy', 10)
    pos_pub = node.create_publisher(Position, f'{args.cf}/cmd_position', 10)
    ref_pub = node.create_publisher(PoseStamped, f'{args.cf}/reference', 10)
    takeoff_cli = node.create_client(Takeoff, f'{args.cf}/takeoff')
    land_cli = node.create_client(Land, f'{args.cf}/land')
    stop_cli = node.create_client(NotifySetpointsStop, f'{args.cf}/notify_setpoints_stop')
    arm_cli = node.create_client(Arm, f'{args.cf}/arm')

    ctrl = StudentController(args.mode, args.hover_thrust, args.max_tilt)
    s = {'state': None, 'phase': 'wait', 't_phase': None, 'start': None, 'last': None}

    def hand_back_and_land(reason):
        log.info(f'{reason}: handing back to the built-in commander and landing')
        stop_cli.call_async(NotifySetpointsStop.Request(remain_valid_millisecs=100))
        land_cli.call_async(Land.Request(height=0.04, duration=secs(2.5)))
        s['phase'], s['t_phase'] = 'land', now()

    def outside_safety_box(st):
        x, y, z = st['pos']
        x0, y0, _ = s['start']
        if math.hypot(x - x0, y - y0) > args.max_dist:
            return f'more than {args.max_dist} m from the start point'
        if z > args.max_height:
            return f'higher than {args.max_height} m'
        if abs(st['roll']) > args.max_angle or abs(st['pitch']) > args.max_angle:
            return f'tilted more than {args.max_angle} deg'
        return None

    def on_odom(msg):
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        roll, pitch, yaw = euler_deg(q.w, q.x, q.y, q.z)
        s['state'] = {'pos': (p.x, p.y, p.z), 'vel': (v.x, v.y, v.z),
                      'roll': roll, 'pitch': pitch, 'yaw': yaw}

    node.create_subscription(Odometry, f'{args.cf}/odom', on_odom, 10)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def secs(t):
        return Duration(seconds=t).to_msg()

    def tick():
        t = now()
        if s['phase'] == 'wait':
            if s['state'] is None or not takeoff_cli.service_is_ready():
                return
            if args.real:
                if not arm_cli.service_is_ready():
                    return
                log.info('arming (propellers will start spinning)')
                arm_cli.call_async(Arm.Request(arm=True))
                s['phase'], s['t_phase'] = 'arming', t
            else:
                s['phase'], s['t_phase'] = 'arming', t - 1.0  # the simulator needs no arming
        elif s['phase'] == 'arming':
            if t - s['t_phase'] < 1.0:
                return
            log.info(f'taking off to {args.height} m (built-in commander)')
            takeoff_cli.call_async(Takeoff.Request(height=args.height, duration=secs(2.5)))
            s['phase'], s['t_phase'] = 'takeoff', t
        elif s['phase'] == 'takeoff':
            if t - s['t_phase'] > 4.0:
                log.info(f'handing over to the student controller: mode={args.mode}, '
                         f'scenario={args.scenario}'
                         + (' [ONBOARD position controller]' if args.onboard else ''))
                s['start'] = s['state']['pos']
                ctrl.reset()
                s['phase'], s['t_phase'], s['last'] = 'control', t, t
        elif s['phase'] == 'control':
            problem = outside_safety_box(s['state'])
            if problem:
                log.error(f'SAFETY: drone is {problem}')
                hand_back_and_land('safety limit')
                return
            tau = t - s['t_phase']
            dt = max(1e-3, t - s['last'])
            s['last'] = t
            ref, ref_vel = reference(args.scenario, tau, s['start'])
            ref = (ref[0], ref[1], ref[2] - 0.5 + args.height)
            if args.onboard:
                pm = Position()
                pm.header.stamp = node.get_clock().now().to_msg()
                pm.header.frame_id = 'world'
                pm.x, pm.y, pm.z, pm.yaw = float(ref[0]), float(ref[1]), float(ref[2]), 0.0
                pos_pub.publish(pm)
            else:
                lx, ly, yr, thr = ctrl.update(s['state'], ref, dt, ref_vel)
                m = Twist()
                m.linear.x, m.linear.y, m.angular.z = float(lx), float(ly), float(yr)
                m.linear.z = float(min(max(thr, 0.0), 60000.0))
                cmd_pub.publish(m)
            r = PoseStamped()
            r.header.stamp = node.get_clock().now().to_msg()
            r.header.frame_id = 'world'
            r.pose.position.x, r.pose.position.y, r.pose.position.z = ref
            ref_pub.publish(r)
            if tau > args.duration:
                hand_back_and_land('finished')
        elif s['phase'] == 'land':
            if t - s['t_phase'] > 3.5:
                if args.real:
                    arm_cli.call_async(Arm.Request(arm=False))
                    log.info('disarmed')
                log.info('done')
                s['phase'] = 'done'

    node.create_timer(0.01, tick)  # 100 Hz in simulated (or real) time
    try:
        while rclpy.ok() and s['phase'] != 'done':
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        log.warn('Ctrl+C: landing. For an immediate motor stop run: '
                 f'ros2 service call /{args.cf}/emergency std_srvs/srv/Empty')
        stop_cli.call_async(NotifySetpointsStop.Request(remain_valid_millisecs=100))
        land_cli.call_async(Land.Request(height=0.04, duration=secs(2.5)))
        for _ in range(5):  # give the requests a moment to go out
            rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
