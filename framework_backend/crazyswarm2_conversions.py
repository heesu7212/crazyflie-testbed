"""Pure unit and sign conversions between the framework and Crazyswarm2.

No ROS imports here, so these functions can be unit tested anywhere.

Goal: the Crazyswarm2 path must put exactly the same setpoint into the
firmware as CrazyflieCommandAdapter (cflib send_setpoint_manual, rate=True),
and must return exactly the same DroneState conventions as
CrazyflieStateProvider (stateEstimate.* and stateEstimateZ.rate* logs).

Firmware setpoint produced by CrazyflieCommandAdapter
(cflib send_setpoint_manual packs -pitch; manualDecoder copies the packet):
    attitudeRate.roll  = +deg(roll_rate)
    attitudeRate.pitch = -deg(pitch_rate)
    attitudeRate.yaw   = +deg(yaw_rate)
    thrust             = 10001 + thrust * (60000 - 10001)

Crazyswarm2 cmd_vel_legacy (Twist), with flightmode.stabModeRoll/Pitch = 0:
    cpp backend   : packet = (lin.y, -lin.x, ang.z, lin.z)  (crazyflie_cpp packs as is)
    cflib backend : packet = (lin.y, +lin.x, ang.z, lin.z)  (cflib send_setpoint negates pitch again)
    patched sim   : same as cpp backend
    firmware RPYT : attitudeRate.roll = r, attitudeRate.pitch = p, attitudeRate.yaw = -y

Solving for the Twist that gives the same firmware setpoint:
    lin.y = +deg(roll_rate)
    lin.x = +deg(pitch_rate)   (cpp / sim)     -deg(pitch_rate)   (cflib)
    ang.z = -deg(yaw_rate)
    lin.z = 10001 + thrust * 49999
"""
from __future__ import annotations

import math

THRUST_MIN_RAW = 10001.0
THRUST_MAX_RAW = 60000.0


def thrust_to_raw(thrust: float) -> float:
    """Normalized thrust [0, 1] -> Crazyflie raw thrust, same as cflib send_setpoint_manual."""
    t = min(max(float(thrust), 0.0), 1.0)
    return THRUST_MIN_RAW + t * (THRUST_MAX_RAW - THRUST_MIN_RAW)


def command_to_twist_values(roll_rate: float, pitch_rate: float, yaw_rate: float,
                            thrust: float, backend: str = 'cpp'):
    """Body rates (rad/s) + normalized thrust -> (lin_x, lin_y, lin_z, ang_z) for cmd_vel_legacy."""
    if backend not in ('cpp', 'sim', 'cflib'):
        raise ValueError("backend must be 'cpp', 'sim' or 'cflib'")
    pitch_sign = -1.0 if backend == 'cflib' else 1.0
    lin_x = pitch_sign * math.degrees(pitch_rate)
    lin_y = math.degrees(roll_rate)
    ang_z = -math.degrees(yaw_rate)
    lin_z = thrust_to_raw(thrust)
    return lin_x, lin_y, lin_z, ang_z


def quaternion_to_framework_attitude(qw: float, qx: float, qy: float, qz: float):
    """Quaternion (odom) -> (roll, pitch, yaw) in rad, in the framework's convention.

    CrazyflieStateProvider logs stateEstimate.pitch, which uses the firmware's
    legacy sign (Kalman: pitch = -pitch). So pitch is negated here to match.
    """
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return roll, -pitch, yaw


def body_rates_from_omega(wx: float, wy: float, wz: float):
    """Physical body angular velocity (rad/s) -> (p, q, r) in the framework's convention.

    stateEstimateZ.ratePitch is -gyro.y in the firmware, so q is negated.
    """
    return wx, -wy, wz


def body_rates_from_log(rate_roll_mrad: float, rate_pitch_mrad: float, rate_yaw_mrad: float):
    """stateEstimateZ.rateRoll/ratePitch/rateYaw (mrad/s, already firmware sign) -> rad/s."""
    return rate_roll_mrad / 1000.0, rate_pitch_mrad / 1000.0, rate_yaw_mrad / 1000.0
