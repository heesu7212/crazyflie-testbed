"""Backends the console can fly through.

demo        offline demo drone (testbed_console/demo_sim.py), no ROS
sim         Crazyswarm2 simulator (patched; numpy or MuJoCo physics)
cpp         real drone through Crazyswarm2's C++ server
cflib       real drone (or CrazySim) through Crazyswarm2's cflib server

Every backend gives the flight the same pieces: a state provider and a command
adapter in the framework's interfaces, arming, and the built-in commander
(takeoff, land, hand back, emergency stop).
"""
from __future__ import annotations

import math
import time

import numpy as np

BACKENDS = {
    'demo': {'label': 'Demo (offline, no ROS)', 'real': False, 'hover_thrust': 0.448},
    'sim': {'label': 'Crazyswarm2 simulator', 'real': False, 'hover_thrust': 0.663},
    'cpp': {'label': 'Real drone (Crazyswarm2 cpp)', 'real': True, 'hover_thrust': 0.448},
    'cflib': {'label': 'Real drone (Crazyswarm2 cflib)', 'real': True, 'hover_thrust': 0.448},
}


def _framework_state(pos, vel, quat, omega, stamp):
    from framework_backend.crazyswarm2_conversions import (
        body_rates_from_omega, quaternion_to_framework_attitude)
    from velocity_control_framework.interfaces import DroneState
    roll, pitch, yaw = quaternion_to_framework_attitude(*quat)
    p, q, r = body_rates_from_omega(*omega)
    return DroneState(position=np.asarray(pos, dtype=np.float64).copy(),
                      velocity=np.asarray(vel, dtype=np.float64).copy(),
                      roll=roll, pitch=pitch, yaw=yaw, timestamp=stamp, p=p, q=q, r=r)


# ---------------------------------------------------------------- demo -------
class _DemoProvider:
    def __init__(self, drone):
        self._drone = drone

    def start(self):
        pass

    def stop(self):
        pass

    def get_state(self):
        t = time.monotonic()
        pos, vel, quat, omega, _ = self._drone.snapshot()
        return _framework_state(pos, vel, quat, omega, t)


class _DemoAdapter:
    def __init__(self, drone):
        self._drone = drone
        self._unlocked = False

    def send(self, command):
        from framework_backend.crazyswarm2_conversions import command_to_twist_values
        if not self._unlocked:
            self._drone.cmd_vel_legacy(0.0, 0.0, 0.0, 0.0)   # thrust-lock release, like the adapter
            self._unlocked = True
        self._drone.cmd_vel_legacy(*command_to_twist_values(
            command.roll_rate, command.pitch_rate, command.yaw_rate, command.thrust, 'sim'))

    def stop(self):
        for _ in range(3):
            self._drone.cmd_vel_legacy(0.0, 0.0, 0.0, 0.0)
        self._unlocked = False


class DemoBackend:
    name = 'demo'

    def __init__(self, cf_name='cf231'):
        from .demo_sim import DemoDrone
        self.cf_name = cf_name
        self.drone = DemoDrone()

    def connect(self):
        pass

    def close(self):
        pass

    def make_provider(self):
        return _DemoProvider(self.drone)

    def make_adapter(self):
        return _DemoAdapter(self.drone)

    def request_arming(self):
        self.drone.arm(True)

    def disarm(self):
        self.drone.arm(False)

    def takeoff(self, height, duration):
        if not self.drone.armed:
            self.drone.arm(True)
        self.drone.takeoff(height, duration)

    def land(self):
        self.drone.land()

    def hand_back(self):
        self.drone.hand_back()

    def emergency(self):
        self.drone.emergency()

    def reset(self):
        self.drone.reset()

    supervisor_status = None

    def telemetry(self):
        pos, vel, quat, omega, stamp = self.drone.snapshot()
        s = _framework_state(pos, vel, quat, omega, stamp)
        return s, {'battery_v': self.drone.battery_voltage(),
                   'tumbled': self.drone.tumbled, 'armed': self.drone.armed}


# ---------------------------------------------------------------- ROS --------
class Crazyswarm2Backend:
    """sim, cpp or cflib, through framework_backend/ (Crazyswarm2 must be running)."""

    def __init__(self, name, cf_name='cf231'):
        self.name = name
        self.cf_name = cf_name
        self.conn = None
        self._telemetry = None

    def connect(self):
        from framework_backend.crazyswarm2_connection import Crazyswarm2Connection
        from framework_backend.crazyswarm2_state_provider import Crazyswarm2StateProvider
        self.conn = Crazyswarm2Connection(self.cf_name, backend=self.name,
                                          node_name='testbed_console')
        self._telemetry = Crazyswarm2StateProvider(self.conn)
        try:
            self._telemetry.start(timeout=3.0)
        except Exception:
            self.close()
            raise

    def close(self):
        if self._telemetry is not None:
            try:
                self._telemetry.stop()
            except Exception:
                pass
        if self.conn is not None:
            self.conn.close()
        self.conn = self._telemetry = None

    def make_provider(self):
        from framework_backend.crazyswarm2_state_provider import Crazyswarm2StateProvider
        return Crazyswarm2StateProvider(self.conn)

    def make_adapter(self):
        from framework_backend.crazyswarm2_command_adapter import Crazyswarm2CommandAdapter
        return Crazyswarm2CommandAdapter(self.conn)

    def request_arming(self):
        self.conn.request_arming()

    def disarm(self):
        self.conn.arm(False)

    def takeoff(self, height, duration):
        self.conn.arm(True)
        self.conn.takeoff(height, duration)

    def land(self):
        self.conn.land()

    def hand_back(self):
        self.conn.hand_back()

    def emergency(self):
        self.conn.emergency()

    def reset(self):
        pass

    @property
    def supervisor_status(self):
        return None if self.name == 'sim' else self.conn.supervisor_status

    def telemetry(self):
        s = self._telemetry.get_state()
        extra = {'battery_v': self.conn.battery_voltage, 'armed': None, 'tumbled': None}
        if self.name != 'sim':
            try:
                sup = self.conn.supervisor_status()
                extra.update(armed=sup['is_armed'], tumbled=sup['is_tumbled'] or sup['is_crashed'],
                             locked=sup['is_locked'], can_fly=sup['can_fly'])
            except Exception:
                pass
        return s, extra


def make_backend(name, cf_name='cf231'):
    if name not in BACKENDS:
        raise ValueError(f'unknown backend {name!r}')
    if name == 'demo':
        return DemoBackend(cf_name)
    return Crazyswarm2Backend(name, cf_name)


def state_to_dict(s):
    return {
        'pos': [float(v) for v in s.position],
        'vel': [float(v) for v in s.velocity],
        'rpy_deg': [math.degrees(s.roll), math.degrees(s.pitch), math.degrees(s.yaw)],
        'rates_deg': [math.degrees(s.p), math.degrees(s.q), math.degrees(s.r)],
    }
