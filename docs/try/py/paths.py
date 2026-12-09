"""Flight paths: any function of time, or waypoints typed in the console.

A path only describes the part of the flight the student cares about. The
console wraps it the same way every time:

    on the ground -> TAKEOFF to where the path starts -> SETTLE (1 s)
    -> PATH (the student's function) -> RETURN above the takeoff spot -> LANDING

Positions are in metres relative to the takeoff spot: x and y on the floor,
z = height above the floor. Takeoff, return and landing use minimum-jerk
moves, so the reference is smooth at both ends of the student's path.

Before every flight the path is sampled and checked against LIMITS. A path
outside them is refused. Chris's flight program still enforces its own hard
envelope on the measured state during the flight.

Plain Python on purpose (no numpy): the website's in-browser demo runs this
same file. The website copy is made by tools/sync_web_demo.py.
"""
from __future__ import annotations

import importlib.util
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from pathlib import Path
from typing import Callable

LIMITS = {
    'max_distance_m': 1.0,      # from the takeoff spot, on the floor plane
    'min_height_m': 0.15,
    'max_height_m': 1.0,
    'max_duration_s': 120.0,
    'warn_speed_m_s': 0.5,      # the flight stops if the drone itself goes over 0.75 m/s
}
MOVE_SPEED = 0.25               # m/s, peak speed of the takeoff / return moves
LAND_SPEED = 0.15               # m/s, peak speed going down to land
SETTLE_S = 1.0
VEL_CLIP = 1.0                  # m/s per axis: a jump (step) in the path does not become a huge velocity


class PathPhase(Enum):
    ARMED_IDLE = auto()
    TAKEOFF = auto()
    SETTLE = auto()
    PATH = auto()
    RETURN = auto()
    LANDING = auto()
    COMPLETE = auto()


@dataclass
class PathSpec:
    id: str
    label: str
    duration: float
    fn: Callable[[float], tuple]     # t in [0, duration] -> (x, y, z) or (x, y, z, yaw)
    source: object = None            # the file's code or the waypoint list, saved with the flight

    def at(self, t: float):
        out = self.fn(min(max(t, 0.0), self.duration))
        if len(out) not in (3, 4):
            raise ValueError('path(t) must return (x, y, z) or (x, y, z, yaw)')
        pos = (float(out[0]), float(out[1]), float(out[2]))
        yaw = float(out[3]) if len(out) == 4 else None
        return pos, yaw


# ---------------------------------------------------------------- small vector helpers
def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def _norm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _lerp(a, b, s):
    return _add(a, _scale(_sub(b, a), s))


def _clip(v, lo, hi):
    return min(max(v, lo), hi)


# ---------------------------------------------------------------- sources
def path_from_module(module, file_id: str, source=None) -> PathSpec:
    fn = getattr(module, 'path', None)
    if not callable(fn):
        raise AttributeError(f'{file_id}.py must define path(t)')
    duration = getattr(module, 'DURATION', None)
    if not isinstance(duration, (int, float)) or not duration > 0:
        raise ValueError(f'{file_id}.py must set DURATION (seconds, > 0)')
    return PathSpec(file_id, first_doc_line(module.__doc__) or file_id, float(duration), fn, source)


def load_path_file(file: Path) -> PathSpec:
    spec = importlib.util.spec_from_file_location(f'student_path_{file.stem}_{time.time_ns()}', file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)            # fresh load: picks up the latest edits
    return path_from_module(module, file.stem, file.read_text(encoding='utf-8'))


def waypoint_spec(points: list[dict]) -> PathSpec:
    """points: [{x, y, z, t}], t = seconds to get to this point from the previous one."""
    if not points:
        raise ValueError('add at least one waypoint')
    pts = [(float(p['x']), float(p['y']), float(p['z'])) for p in points]
    times = [0.0]
    for p in points[1:]:
        dt = float(p['t'])
        if not dt > 0:
            raise ValueError('each waypoint after the first needs a time > 0 s')
        times.append(times[-1] + dt)
    duration = max(times[-1], 2.0)           # a single point hovers for 2 s

    def fn(t):
        for i in range(1, len(pts)):
            if t <= times[i]:
                return _lerp(pts[i - 1], pts[i], _min_jerk((t - times[i - 1]) / (times[i] - times[i - 1])))
        return pts[-1]
    return PathSpec('waypoints', 'Waypoints', duration, fn, [dict(p) for p in points])


def first_doc_line(doc: str | None) -> str:
    return (doc or '').strip().split('\n', 1)[0].strip().rstrip('.')


# ---------------------------------------------------------------- checks
def check(spec: PathSpec) -> dict:
    """Sample the path at 50 Hz. Errors block the flight, warnings do not."""
    errors, warnings = [], []
    if spec.duration > LIMITS['max_duration_s']:
        errors.append(f'DURATION is {spec.duration:.0f} s; the limit is {LIMITS["max_duration_s"]:.0f} s.')
    end = min(spec.duration, LIMITS['max_duration_s'])
    ts = [k * 0.02 for k in range(int(end / 0.02 + 1e-9) + 1)]
    pos = []
    for t in ts:
        try:
            p, yaw = spec.at(t)
        except Exception as error:               # noqa: BLE001
            errors.append(f'path({t:.2f}) raised {type(error).__name__}: {error}')
            break
        if not all(math.isfinite(v) for v in p) or (yaw is not None and not math.isfinite(yaw)):
            errors.append(f'path({t:.2f}) is not a finite number.')
            break
        pos.append(p)
    if errors:
        return {'errors': errors, 'warnings': warnings}
    dist = [math.hypot(p[0], p[1]) for p in pos]
    i = max(range(len(pos)), key=dist.__getitem__)
    if dist[i] > LIMITS['max_distance_m'] + 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {dist[i]:.2f} m from the takeoff spot '
                      f'(limit {LIMITS["max_distance_m"]:.1f} m).')
    i = min(range(len(pos)), key=lambda k: pos[k][2])
    if pos[i][2] < LIMITS['min_height_m'] - 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {pos[i][2]:.2f} m high '
                      f'(lowest allowed {LIMITS["min_height_m"]:.2f} m; landing is added for you).')
    i = max(range(len(pos)), key=lambda k: pos[k][2])
    if pos[i][2] > LIMITS['max_height_m'] + 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {pos[i][2]:.2f} m high '
                      f'(highest allowed {LIMITS["max_height_m"]:.1f} m).')
    step = [_norm(_sub(pos[k + 1], pos[k])) for k in range(len(pos) - 1)]
    jumps = [s > 0.05 for s in step]             # > 2.5 m/s between samples: a step, not a speed
    if any(jumps):
        k = jumps.index(True)
        warnings.append(f'The path jumps by {step[k]:.2f} m at t = {ts[k + 1]:.1f} s (a step). '
                        'Fine for a step-response test; keep steps small.')
    smooth = [0.0 if j else s / 0.02 for s, j in zip(step, jumps)]
    if smooth:
        k = max(range(len(smooth)), key=smooth.__getitem__)
        if smooth[k] > LIMITS['warn_speed_m_s']:
            warnings.append(f'The path moves at {smooth[k]:.2f} m/s at t = {ts[k]:.1f} s. The flight stops '
                            'if the drone goes faster than 0.75 m/s.')
    heights = [p[2] for p in pos]
    return {'errors': errors, 'warnings': warnings,
            'distance_m': max(dist), 'height_m': [min(heights), max(heights)]}


# ---------------------------------------------------------------- reference
class FreeFlightReference:
    """Takeoff + the student's path + return + landing, as one reference in time."""

    def __init__(self, spec: PathSpec, initial_position, initial_yaw: float, start_time: float):
        self.spec = spec
        self.ground = tuple(float(v) for v in initial_position)
        self.yaw0 = float(initial_yaw)
        self.start_time = float(start_time)
        p_start, _ = spec.at(0.0)
        p_end, _ = spec.at(spec.duration)
        self.first = _add(self.ground, p_start)
        self.last = _add(self.ground, p_end)
        self.above = (self.ground[0], self.ground[1], self.last[2])
        # A minimum-jerk move over distance d in time T peaks at 1.875 d / T: size T so the peak
        # speed is MOVE_SPEED (LAND_SPEED going down).
        self.t_takeoff = max(2.5, 1.875 * _norm(_sub(self.first, self.ground)) / MOVE_SPEED)
        self.t_return = max(1.5, 1.875 * _norm(_sub(self.above, self.last)) / MOVE_SPEED)
        self.t_land = max(2.5, 1.875 * (self.above[2] - self.ground[2]) / LAND_SPEED)
        self.bounds = []
        total = 0.0
        for d in (self.t_takeoff, SETTLE_S, spec.duration, self.t_return, self.t_land):
            total += d
            self.bounds.append(total)
        self.total_duration = total

    def _phase(self, tau: float) -> PathPhase:
        if tau < 0:
            return PathPhase.ARMED_IDLE
        for k, ph in enumerate((PathPhase.TAKEOFF, PathPhase.SETTLE, PathPhase.PATH,
                                PathPhase.RETURN, PathPhase.LANDING)):
            if tau < self.bounds[k]:
                return ph
        return PathPhase.COMPLETE

    def get_state(self, current_time: float) -> PathPhase:
        return self._phase(current_time - self.start_time)

    def _yaw(self, t):
        yaw = self.spec.at(t)[1]
        return self.yaw0 if yaw is None else yaw

    def _pose(self, tau: float):
        """Position and yaw at flight time tau."""
        ph = self._phase(tau)
        if ph is PathPhase.ARMED_IDLE:
            return self.ground, self.yaw0
        if ph is PathPhase.COMPLETE:
            return self.ground, self._yaw(self.spec.duration)
        if ph is PathPhase.TAKEOFF:
            return _lerp(self.ground, self.first, _min_jerk(tau / self.t_takeoff)), self.yaw0
        if ph is PathPhase.SETTLE:
            return self.first, self._yaw(0.0)
        if ph is PathPhase.PATH:
            p, yaw = self.spec.at(tau - self.bounds[1])
            return _add(self.ground, p), self.yaw0 if yaw is None else yaw
        if ph is PathPhase.RETURN:
            s = _min_jerk((tau - self.bounds[2]) / self.t_return)
            return _lerp(self.last, self.above, s), self._yaw(self.spec.duration)
        s = _min_jerk((tau - self.bounds[3]) / self.t_land)
        return _lerp(self.above, self.ground, s), self._yaw(self.spec.duration)

    def get_reference(self, current_time: float):
        from velocity_control_framework.interfaces import Reference
        tau = current_time - self.start_time
        h = 1e-3
        p, yaw = self._pose(tau)
        p1, y1 = self._pose(tau + h)
        p0, y0 = self._pose(tau - h)
        vel = tuple(_clip((p1[k] - p0[k]) / (2 * h), -VEL_CLIP, VEL_CLIP) for k in range(3))
        yaw_rate = _clip(math.remainder(y1 - y0, 2 * math.pi) / (2 * h), -1.0, 1.0)
        return Reference(position=list(p), velocity=list(vel), yaw=float(yaw), yaw_rate=float(yaw_rate),
                         timestamp=float(current_time))

    def preview(self, dt: float = 0.05):
        """Whole flight sampled for drawing: [[x, y, z], ...] relative to the takeoff spot."""
        n = int(self.total_duration / dt + 1e-9) + 1
        return [[round(v, 4) for v in _sub(self._pose(k * dt)[0], self.ground)] for k in range(n)]


def _min_jerk(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)
