"""Starter PD: cascaded PD controller (template)

Copy this file, rename it, and change update(). The console lists every .py
file in this folder; the first line of the docstring is its name in the list.

Rules (Chris's framework, velocity_control_framework.interfaces.Controller):
  - define make_controller(hover_thrust) that returns your controller object
  - the object has reset() and update(state, reference, dt)
  - update() returns BodyRateThrustCommand(roll_rate, pitch_rate, yaw_rate, thrust)
      rates in rad/s, thrust normalized 0..1 (hover_thrust keeps the drone level in the air)
  - never talk to the drone directly: the console does that, the same way in
    simulation and on the real drone

What you get every step (state: DroneState, units SI):
  state.position, state.velocity   numpy arrays [x, y, z] in metres, m/s (world frame)
  state.roll, state.pitch, state.yaw   radians
  state.p, state.q, state.r            body rates, rad/s
  reference.position, reference.velocity, reference.yaw   where the drone should be now
  dt                                   seconds since the last update (about 0.02)

Sign conventions: the Crazyflie uses a legacy pitch sign. The four SIGN_*
constants below are the ones Chris identified on the real drone; keep them
unless you know why you change them.
"""
from __future__ import annotations

import math

from velocity_control_framework.interfaces import BodyRateThrustCommand

G = 9.81

# Crazyflie conventions (from Chris's hardware-validated configuration)
SIGN_ACCEL_X_TO_PITCH = -1     # desired body-x acceleration -> desired pitch
SIGN_ACCEL_Y_TO_ROLL = -1      # desired body-y acceleration -> desired roll
SIGN_ROLL_RATE = +1            # roll error -> roll-rate command
SIGN_PITCH_RATE = -1           # pitch error -> pitch-rate command


def _clamp(value, low, high):
    return max(low, min(high, value))


class MyController:
    def __init__(self, hover_thrust: float):
        self.hover_thrust = hover_thrust
        # ---- gains: start here ------------------------------------------------
        self.kp_xy, self.kd_xy = 1.2, 1.0        # position PD  -> acceleration (m/s^2)
        self.max_accel_xy = 0.5                  # m/s^2
        self.max_tilt = math.radians(5.0)        # rad
        self.k_tilt = 4.0                        # tilt error -> body rate (1/s)
        self.max_rate = 0.4                      # rad/s
        self.kp_z, self.ki_z, self.kd_z = 0.12, 0.04, 0.10   # altitude PID -> thrust
        self.k_yaw = 1.0                         # yaw error -> yaw rate (1/s)
        self.reset()

    def reset(self) -> None:
        self.z_integral = 0.0

    def update(self, state, reference, dt):
        # 1. horizontal position -> desired acceleration (world frame)
        ex = reference.position[0] - state.position[0]
        ey = reference.position[1] - state.position[1]
        evx = reference.velocity[0] - state.velocity[0]
        evy = reference.velocity[1] - state.velocity[1]
        ax = _clamp(self.kp_xy * ex + self.kd_xy * evx, -self.max_accel_xy, self.max_accel_xy)
        ay = _clamp(self.kp_xy * ey + self.kd_xy * evy, -self.max_accel_xy, self.max_accel_xy)

        # 2. world -> body frame (rotate by -yaw), then acceleration -> desired tilt
        c, s = math.cos(state.yaw), math.sin(state.yaw)
        ax_body, ay_body = c * ax + s * ay, -s * ax + c * ay
        pitch_des = _clamp(SIGN_ACCEL_X_TO_PITCH * math.atan2(ax_body, G), -self.max_tilt, self.max_tilt)
        roll_des = _clamp(SIGN_ACCEL_Y_TO_ROLL * math.atan2(ay_body, G), -self.max_tilt, self.max_tilt)

        # 3. tilt error -> body-rate commands (the drone's firmware tracks these)
        roll_rate = _clamp(SIGN_ROLL_RATE * self.k_tilt * (roll_des - state.roll), -self.max_rate, self.max_rate)
        pitch_rate = _clamp(SIGN_PITCH_RATE * self.k_tilt * (pitch_des - state.pitch), -self.max_rate, self.max_rate)

        # 4. altitude PID -> total thrust around the hover value
        ez = reference.position[2] - state.position[2]
        evz = reference.velocity[2] - state.velocity[2]
        self.z_integral = _clamp(self.z_integral + ez * dt, -0.5, 0.5)
        thrust = _clamp(self.hover_thrust + self.kp_z * ez + self.ki_z * self.z_integral + self.kd_z * evz,
                        self.hover_thrust - 0.08, self.hover_thrust + 0.08)

        # 5. heading
        yaw_error = math.atan2(math.sin(reference.yaw - state.yaw), math.cos(reference.yaw - state.yaw))
        yaw_rate = _clamp(self.k_yaw * yaw_error, -0.5, 0.5)

        return BodyRateThrustCommand(roll_rate, pitch_rate, yaw_rate, thrust)


def make_controller(hover_thrust: float):
    return MyController(hover_thrust)
