"""Offline demo drone: no ROS, no firmware build, no hardware.

For trying the console and a controller anywhere (a laptop, a classroom).
It is NOT the validated simulator: use Crazyswarm2 + MuJoCo for that.

What it keeps from the real system:
- the exact command path and signs: framework command -> cmd_vel_legacy Twist
  (crazyswarm2_conversions, 'sim' backend) -> firmware RPYT setpoint in rate mode
  -> firmware rate loop (drives gyro.x, -gyro.y, gyro.z);
- the exact state path: physical state -> framework DroneState
  (legacy pitch sign, q = -gyro.y);
- raw thrust units: hover at the real drone's measured value (about 32,400 raw);
- a built-in commander for takeoff, landing and position hold, like the firmware's.

What it simplifies: the firmware rate PID and the motors are a first-order
response of the body rates, and the airframe is a point mass with linear drag.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np

G = 9.81
STEP_S = 0.001


def _quat_mult(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def _rotation(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def _euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class DemoDrone:
    """Thread-safe demo drone. Time advances with the wall clock on every access."""

    def __init__(self, mass_kg: float = 0.035, hover_raw: float = 32400.0,
                 rate_time_constant_s: float = 0.04, drag: float = 0.08,
                 battery_v: float = 4.1) -> None:
        self.mass = mass_kg
        self.hover_raw = hover_raw
        self.tau = rate_time_constant_s
        self.drag = drag
        self._lock = threading.RLock()
        self._battery0 = battery_v
        self.reset()

    # ---- state ----------------------------------------------------------
    def reset(self) -> None:
        with self._lock:
            self.pos = np.zeros(3)
            self.vel = np.zeros(3)
            self.q = np.array([1.0, 0.0, 0.0, 0.0])
            self.omega = np.zeros(3)          # physical body rates, rad/s
            self.mode = 'off'                 # off | rate | hl
            self.armed = False
            self.thrust_locked = True
            self.rate_sp = np.zeros(3)        # firmware attitudeRate (deg/s, legacy)
            self.thrust_raw = 0.0
            self.hl_target = np.zeros(3)
            self.hl_plan = None               # (t0, z0, z1, duration, land)
            self.flight_time = 0.0
            self.tumbled = False
            self._t = time.monotonic()
            self.stamp = self._t

    def battery_voltage(self) -> float:
        with self._lock:
            return max(3.3, self._battery0 - 0.004 * self.flight_time)

    def snapshot(self):
        """Advance to now and return (pos, vel, quat, omega, stamp)."""
        with self._lock:
            self._advance()
            return self.pos.copy(), self.vel.copy(), self.q.copy(), self.omega.copy(), self.stamp

    def euler(self):
        with self._lock:
            return _euler(self.q)

    # ---- inputs ---------------------------------------------------------
    def arm(self, on: bool) -> None:
        with self._lock:
            self._advance()
            if on and self.tumbled:
                raise RuntimeError('demo drone is tumbled: reset it first')
            self.armed = on
            if not on:
                self.mode, self.thrust_raw = 'off', 0.0

    def cmd_vel_legacy(self, lin_x: float, lin_y: float, lin_z: float, ang_z: float) -> None:
        """Same handling as the patched Crazyswarm2 sim server + firmware RPYT commander (rate mode)."""
        with self._lock:
            self._advance()
            roll, pitch, yawrate = lin_y, -lin_x, ang_z
            thrust = min(max(lin_z, 0.0), 60000.0)
            if thrust == 0.0:
                self.thrust_locked = False
            self.mode = 'rate'
            self.hl_plan = None
            self.rate_sp = np.array([roll, pitch, -yawrate])
            self.thrust_raw = 0.0 if (self.thrust_locked or thrust < 1000.0) else thrust

    def takeoff(self, height: float, duration: float) -> None:
        with self._lock:
            self._advance()
            if not self.armed:
                return
            self.mode = 'hl'
            self.hl_target = self.pos.copy()
            self.hl_plan = (self._t, self.pos[2], self.pos[2] + height, max(duration, 0.1), False)

    def land(self, height: float = 0.04, duration: float = 2.5) -> None:
        with self._lock:
            self._advance()
            self.mode = 'hl'
            self.hl_target = self.pos.copy()
            self.hl_plan = (self._t, self.pos[2], height, max(duration, 0.1), True)

    def hand_back(self) -> None:
        """notify_setpoints_stop: the built-in commander holds the current position."""
        with self._lock:
            self._advance()
            self.mode = 'hl'
            self.hl_target = self.pos.copy()
            self.hl_plan = None

    def emergency(self) -> None:
        with self._lock:
            self._advance()
            self.mode, self.thrust_raw, self.armed = 'off', 0.0, False

    # ---- physics --------------------------------------------------------
    def _advance(self) -> None:
        now = time.monotonic()
        steps = int(min(now - self._t, 0.5) / STEP_S)
        for _ in range(steps):
            self._step(STEP_S)
        self._t += steps * STEP_S
        if now - self._t > 0.5:  # long pause: skip ahead
            self._t = now
        self.stamp = now

    def _builtin_commander(self, dt: float):
        """Firmware-like position hold / takeoff / landing (physical frame)."""
        if self.hl_plan is not None:
            t0, z0, z1, dur, landing = self.hl_plan
            s = min(1.0, (self._t - t0) / dur)
            self.hl_target[2] = z0 + (z1 - z0) * (3 * s * s - 2 * s * s * s)
            # motors off only once the drone is really down (or 3 s after the plan ends)
            if landing and s >= 1.0 and (self.pos[2] < 0.06 or self._t - t0 > dur + 3.0):
                self.mode, self.thrust_raw, self.armed, self.hl_plan = 'off', 0.0, False, None
                return None
        acc = 12.0 * (self.hl_target - self.pos) - 7.0 * self.vel
        acc[:2] = np.clip(acc[:2], -3.0, 3.0)
        roll_d = -acc[1] / G
        pitch_d = acc[0] / G
        roll, pitch, yaw = _euler(self.q)
        omega_d = np.array([8.0 * (roll_d - roll), 8.0 * (pitch_d - pitch), -2.0 * yaw])
        thrust_n = self.mass * (G + acc[2]) / max(0.5, math.cos(roll) * math.cos(pitch))
        return omega_d, thrust_n

    def _step(self, dt: float) -> None:
        thrust_n = 0.0
        omega_d = np.zeros(3)
        if self.mode == 'rate' and self.armed:
            sp = np.radians(self.rate_sp)
            omega_d = np.array([sp[0], -sp[1], sp[2]])   # rate loop drives (gyro.x, -gyro.y, gyro.z)
            thrust_n = self.mass * G * self.thrust_raw / self.hover_raw
        elif self.mode == 'hl' and self.armed:
            out = self._builtin_commander(dt)
            if out is not None:
                omega_d, thrust_n = out
        on_ground = self.pos[2] <= 1e-4
        if thrust_n > 0.0 or not on_ground:
            self.omega += (omega_d - self.omega) * min(1.0, dt / self.tau)
        else:
            self.omega[:] = 0.0
        dq = 0.5 * _quat_mult(self.q, np.array([0.0, *self.omega]))
        self.q = self.q + dq * dt
        self.q /= np.linalg.norm(self.q)
        acc = _rotation(self.q) @ np.array([0.0, 0.0, thrust_n / self.mass]) - np.array([0, 0, G]) \
            - self.drag * self.vel
        self.vel += acc * dt
        self.pos += self.vel * dt
        if self.pos[2] <= 0.0:
            if self.vel[2] < -1.5:
                self.tumbled = True
            self.pos[2] = 0.0
            self.vel[:] = 0.0
            if thrust_n < self.mass * G:
                self.q = np.array([math.cos(_euler(self.q)[2] / 2), 0.0, 0.0, math.sin(_euler(self.q)[2] / 2)])
                self.omega[:] = 0.0
        else:
            self.flight_time += dt
        roll, pitch, _ = _euler(self.q)
        if abs(roll) > 1.2 or abs(pitch) > 1.2:
            self.tumbled = True
