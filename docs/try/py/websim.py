"""In-browser demo flight (runs in Pyodide on the website; plain Python, numpy optional).

What it is: the console's demo drone, run start to finish faster than real time
in the student's browser, so a controller can be tried with no install.

What it is NOT: Chris's framework or the validated simulator. It provides
stand-ins with the same names and fields as Chris's interface types
(velocity_control_framework.interfaces: DroneState, Reference,
BodyRateThrustCommand) so the same controller file runs here, in the console,
and on the real drone. The flight follows the console's program: takeoff,
the path, return, landing, the same safety envelope numbers and the same
landing check.

Command and state paths keep the real signs (see testbed_console/demo_sim.py):
framework command -> cmd_vel_legacy values (Crazyswarm2 'sim' backend) ->
firmware rate setpoint -> rate loop; physical state -> framework DroneState
(legacy pitch sign, q = -gyro.y).
"""
from __future__ import annotations

import math
import sys
import traceback
import types
from dataclasses import dataclass

try:                                   # loaded on the website when available
    import numpy as _np
except ImportError:                    # plain Python fallback
    _np = None

import paths as P

G = 9.81
STEP_S = 0.002                         # physics step
CONTROL_DT = 0.02                      # 50 Hz, like the console
HOVER_THRUST = 0.448                   # demo drone, same as the real Crazyflie's measured value

# Hard envelope: the same numbers as Chris's ProductionSafetyConfig.
MAX_HORIZONTAL_M = 2.0
MAX_ALTITUDE_M = 1.5
MAX_HORIZONTAL_SPEED = 0.75
MAX_VERTICAL_SPEED = 1.5
MAX_TILT_RAD = 0.45
LANDING_HEIGHT_TOL = 0.05
LANDING_VZ_TOL = 0.05


# ---------------------------------------------------------------- interface stand-ins
class Vec3(tuple):
    """[x, y, z] that also does + - * like a small numpy array (used when numpy is missing)."""

    def __new__(cls, v):
        v = tuple(float(a) for a in v)
        if len(v) != 3:
            raise ValueError('expected 3 values')
        return super().__new__(cls, v)

    def _op(self, other, f):
        o = other if isinstance(other, (tuple, list)) else (other, other, other)
        return Vec3(f(a, b) for a, b in zip(self, o))

    def __add__(self, o): return self._op(o, lambda a, b: a + b)
    __radd__ = __add__
    def __sub__(self, o): return self._op(o, lambda a, b: a - b)
    def __rsub__(self, o): return self._op(o, lambda a, b: b - a)
    def __mul__(self, o): return self._op(o, lambda a, b: a * b)
    __rmul__ = __mul__
    def __truediv__(self, o): return self._op(o, lambda a, b: a / b)
    def __neg__(self): return Vec3(-a for a in self)
    def copy(self): return self


def _vec(value, name):
    v = [float(a) for a in value]
    if len(v) != 3 or not all(math.isfinite(a) for a in v):
        raise ValueError(f'{name} must be 3 finite numbers')
    return _np.array(v, dtype=float) if _np is not None else Vec3(v)


def _finite(value, name):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f'{name} must be finite')
    return value


@dataclass
class DroneState:
    position: object
    velocity: object
    roll: float
    pitch: float
    yaw: float
    timestamp: float = 0.0
    p: float = 0.0
    q: float = 0.0
    r: float = 0.0

    def __post_init__(self):
        self.position = _vec(self.position, 'position')
        self.velocity = _vec(self.velocity, 'velocity')
        for k in ('roll', 'pitch', 'yaw', 'timestamp', 'p', 'q', 'r'):
            setattr(self, k, _finite(getattr(self, k), k))


@dataclass
class Reference:
    position: object
    velocity: object
    yaw: float = 0.0
    yaw_rate: float = 0.0
    timestamp: float = 0.0

    def __post_init__(self):
        self.position = _vec(self.position, 'position')
        self.velocity = _vec(self.velocity, 'velocity')
        for k in ('yaw', 'yaw_rate', 'timestamp'):
            setattr(self, k, _finite(getattr(self, k), k))


@dataclass
class BodyRateThrustCommand:
    roll_rate: float
    pitch_rate: float
    yaw_rate: float
    thrust: float

    def __post_init__(self):
        for k in ('roll_rate', 'pitch_rate', 'yaw_rate', 'thrust'):
            setattr(self, k, _finite(getattr(self, k), k))
        if not 0.0 <= self.thrust <= 1.0:
            raise ValueError('thrust must be within the normalized range [0.0, 1.0]')


def install_interfaces():
    """Make `from velocity_control_framework.interfaces import ...` work in the browser."""
    pkg = types.ModuleType('velocity_control_framework')
    pkg.__path__ = []
    mod = types.ModuleType('velocity_control_framework.interfaces')
    mod.DroneState, mod.Reference, mod.BodyRateThrustCommand = DroneState, Reference, BodyRateThrustCommand
    pkg.interfaces = mod
    sys.modules['velocity_control_framework'] = pkg
    sys.modules['velocity_control_framework.interfaces'] = mod


# ---------------------------------------------------------------- demo drone (pure Python)
def _quat_mult(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def _euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class WebDrone:
    """Same model as testbed_console/demo_sim.py, stepped explicitly instead of by the wall clock."""

    def __init__(self, mass=0.035, hover_raw=32400.0, tau=0.04, drag=0.08):
        self.mass, self.hover_raw, self.tau, self.drag = mass, hover_raw, tau, drag
        self.pos = [0.0, 0.0, 0.0]
        self.vel = [0.0, 0.0, 0.0]
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.omega = [0.0, 0.0, 0.0]
        self.rate_sp = (0.0, 0.0, 0.0)       # firmware attitudeRate (deg/s, legacy)
        self.thrust_raw = 0.0
        self.tumbled = False

    def cmd_vel_legacy(self, lin_x, lin_y, lin_z, ang_z):
        roll, pitch, yawrate = lin_y, -lin_x, ang_z
        thrust = min(max(lin_z, 0.0), 60000.0)
        self.rate_sp = (roll, pitch, -yawrate)
        self.thrust_raw = 0.0 if thrust < 1000.0 else thrust

    def send(self, cmd: BodyRateThrustCommand):
        # Crazyswarm2 'sim' backend conversion (framework_backend/crazyswarm2_conversions.py)
        lin_x = math.degrees(cmd.pitch_rate)
        lin_y = math.degrees(cmd.roll_rate)
        ang_z = -math.degrees(cmd.yaw_rate)
        lin_z = 10001.0 + min(max(cmd.thrust, 0.0), 1.0) * 49999.0
        self.cmd_vel_legacy(lin_x, lin_y, lin_z, ang_z)

    def stop(self):
        self.cmd_vel_legacy(0.0, 0.0, 0.0, 0.0)

    def step(self, dt):
        sp = [math.radians(v) for v in self.rate_sp]
        omega_d = (sp[0], -sp[1], sp[2])               # rate loop drives (gyro.x, -gyro.y, gyro.z)
        thrust_n = self.mass * G * self.thrust_raw / self.hover_raw
        on_ground = self.pos[2] <= 1e-4
        if thrust_n > 0.0 or not on_ground:
            k = min(1.0, dt / self.tau)
            self.omega = [w + (wd - w) * k for w, wd in zip(self.omega, omega_d)]
        else:
            self.omega = [0.0, 0.0, 0.0]
        dq = _quat_mult(self.q, (0.0, *self.omega))
        q = [a + 0.5 * b * dt for a, b in zip(self.q, dq)]
        n = math.sqrt(sum(a * a for a in q))
        self.q = tuple(a / n for a in q)
        w, x, y, z = self.q
        a_t = thrust_n / self.mass                     # body z axis in world frame times thrust
        acc = (a_t * 2 * (x * z + w * y) - self.drag * self.vel[0],
               a_t * 2 * (y * z - w * x) - self.drag * self.vel[1],
               a_t * (1 - 2 * (x * x + y * y)) - G - self.drag * self.vel[2])
        self.vel = [v + a * dt for v, a in zip(self.vel, acc)]
        self.pos = [p + v * dt for p, v in zip(self.pos, self.vel)]
        if self.pos[2] <= 0.0:
            if self.vel[2] < -1.5:
                self.tumbled = True
            self.pos[2] = 0.0
            self.vel = [0.0, 0.0, 0.0]
            if thrust_n < self.mass * G:
                yaw = _euler(self.q)[2]
                self.q = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
                self.omega = [0.0, 0.0, 0.0]
        roll, pitch, _ = _euler(self.q)
        if abs(roll) > 1.2 or abs(pitch) > 1.2:
            self.tumbled = True

    def state(self, t) -> DroneState:
        roll, pitch, yaw = _euler(self.q)
        wx, wy, wz = self.omega
        return DroneState(position=self.pos, velocity=self.vel, roll=roll, pitch=-pitch, yaw=yaw,
                          timestamp=t, p=wx, q=-wy, r=wz)


# ---------------------------------------------------------------- loading student code
def _load_module(code: str, name: str):
    module = types.ModuleType(name)
    module.__file__ = f'{name}.py'
    exec(compile(code, f'{name}.py', 'exec'), module.__dict__)
    return module


def _student_error(error: BaseException, where: str) -> str:
    """One readable line: what went wrong and the line in the student's file."""
    line = ''
    for frame in traceback.extract_tb(error.__traceback__):
        if frame.filename in ('controller.py', 'path.py'):
            line = f' ({frame.filename} line {frame.lineno})'
    if isinstance(error, SyntaxError):
        return f'{where}: syntax error on line {error.lineno}: {error.msg}'
    return f'{where}: {type(error).__name__}: {error}{line}'


# ---------------------------------------------------------------- one flight
def fly(controller_code: str, path_code: str, hover_thrust: float = HOVER_THRUST) -> dict:
    install_interfaces()
    out = {'status': 'failed', 'message': '', 't': [], 'pos': [], 'ref': [], 'rpy': [], 'thrust': [],
           'phase': [], 'preview': []}
    try:
        cmod = _load_module(controller_code, 'controller')
        if not hasattr(cmod, 'make_controller'):
            raise AttributeError('controller.py must define make_controller(hover_thrust)')
        controller = cmod.make_controller(hover_thrust=hover_thrust)
        for m in ('reset', 'update'):
            if not callable(getattr(controller, m, None)):
                raise TypeError(f'the controller has no {m}() method')
    except Exception as error:                    # noqa: BLE001
        out['message'] = _student_error(error, 'Controller')
        return out
    try:
        spec = P.path_from_module(_load_module(path_code, 'path'), 'path', path_code)
        checked = P.check(spec)
    except Exception as error:                    # noqa: BLE001
        out['message'] = _student_error(error, 'Path')
        return out
    out['warnings'] = checked['warnings']
    if checked['errors']:
        out['status'] = 'refused'
        out['message'] = 'Path not allowed: ' + ' '.join(checked['errors'])
        return out

    drone = WebDrone()
    ref = P.FreeFlightReference(spec, drone.pos, 0.0, 0.0)
    out['preview'] = ref.preview(0.1)
    t_end = ref.total_duration + 4.0
    steps = round(CONTROL_DT / STEP_S)
    try:
        controller.reset()
    except Exception as error:                    # noqa: BLE001
        out['message'] = _student_error(error, 'reset()')
        return out
    drone.stop()                                   # zero packet: releases the firmware thrust lock
    t = 0.0
    errors = []
    while True:
        state = drone.state(t)
        phase = ref.get_state(t).name
        reason = _envelope(state, drone)
        if reason:
            out['message'] = f'Stopped at {t:.1f} s: {reason}'
            break
        r = ref.get_reference(t)
        try:
            cmd = controller.update(state, r, CONTROL_DT)
            if not isinstance(cmd, BodyRateThrustCommand):
                raise TypeError(f'update() must return BodyRateThrustCommand, got {type(cmd).__name__}')
        except Exception as error:                # noqa: BLE001
            out['message'] = f'At {t:.1f} s ' + _student_error(error, 'update()')
            break
        _record(out, t, drone, r, cmd, phase)
        if phase in ('PATH',):
            errors.append(math.dist(drone.pos, r.position))
        drone.send(cmd)
        for _ in range(steps):
            drone.step(STEP_S)
        t += CONTROL_DT
        if t >= t_end or (phase == 'COMPLETE' and t >= ref.total_duration + 1.0):
            h, vz = drone.pos[2], drone.vel[2]
            if h <= LANDING_HEIGHT_TOL and abs(vz) <= LANDING_VZ_TOL:
                out['status'] = 'completed'
                out['message'] = 'Flight complete, landing check passed.'
            else:
                out['message'] = f'Landing check failed: {h:.2f} m high, {vz:.2f} m/s at the end.'
            break
    drone.stop()
    if errors:
        out['rms_m'] = math.sqrt(sum(e * e for e in errors) / len(errors))
        out['max_m'] = max(errors)
    return out


def _envelope(state, drone):
    if drone.tumbled:
        return 'the drone tumbled'
    x, y, z = drone.pos
    if math.hypot(x, y) > MAX_HORIZONTAL_M:
        return f'more than {MAX_HORIZONTAL_M:.1f} m from the takeoff spot'
    if z > MAX_ALTITUDE_M:
        return f'higher than {MAX_ALTITUDE_M:.1f} m'
    if math.hypot(drone.vel[0], drone.vel[1]) > MAX_HORIZONTAL_SPEED:
        return f'faster than {MAX_HORIZONTAL_SPEED} m/s sideways'
    if abs(drone.vel[2]) > MAX_VERTICAL_SPEED:
        return f'faster than {MAX_VERTICAL_SPEED} m/s up or down'
    if max(abs(state.roll), abs(state.pitch)) > MAX_TILT_RAD:
        return f'tilted more than {math.degrees(MAX_TILT_RAD):.0f} degrees'
    return ''


def _record(out, t, drone, r, cmd, phase):
    roll, pitch, yaw = _euler(drone.q)
    out['t'].append(round(t, 3))
    out['pos'].append([round(v, 4) for v in drone.pos])
    out['ref'].append([round(float(v), 4) for v in r.position])
    out['rpy'].append([round(math.degrees(roll), 2), round(math.degrees(-pitch), 2), round(math.degrees(yaw), 2)])
    out['thrust'].append(round(cmd.thrust, 4))
    out['phase'].append(phase)
