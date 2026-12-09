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
"""
from __future__ import annotations

import importlib.util
import math
import time
from dataclasses import dataclass
from enum import Enum, auto
from pathlib import Path
from typing import Callable

import numpy as np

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
        pos = np.array([float(out[0]), float(out[1]), float(out[2])])
        yaw = float(out[3]) if len(out) == 4 else None
        return pos, yaw


# ---------------------------------------------------------------- sources
def load_path_file(file: Path) -> PathSpec:
    spec = importlib.util.spec_from_file_location(f'student_path_{file.stem}_{time.time_ns()}', file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)            # fresh load: picks up the latest edits
    fn = getattr(module, 'path', None)
    if not callable(fn):
        raise AttributeError(f'{file.name} must define path(t)')
    duration = getattr(module, 'DURATION', None)
    if not isinstance(duration, (int, float)) or not duration > 0:
        raise ValueError(f'{file.name} must set DURATION (seconds, > 0)')
    return PathSpec(file.stem, first_doc_line(module.__doc__) or file.stem, float(duration), fn,
                    file.read_text(encoding='utf-8'))


def waypoint_spec(points: list[dict]) -> PathSpec:
    """points: [{x, y, z, t}], t = seconds to get to this point from the previous one."""
    if not points:
        raise ValueError('add at least one waypoint')
    pts = [np.array([float(p['x']), float(p['y']), float(p['z'])]) for p in points]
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
                s = _min_jerk((t - times[i - 1]) / (times[i] - times[i - 1]))
                return tuple(pts[i - 1] + (pts[i] - pts[i - 1]) * s)
        return tuple(pts[-1])
    return PathSpec('waypoints', 'Waypoints', duration, fn, [dict(p) for p in points])


def first_doc_line(doc: str | None) -> str:
    return (doc or '').strip().split('\n', 1)[0].strip().rstrip('.')


# ---------------------------------------------------------------- checks
def check(spec: PathSpec) -> dict:
    """Sample the path at 50 Hz. Errors block the flight, warnings do not."""
    errors, warnings = [], []
    if spec.duration > LIMITS['max_duration_s']:
        errors.append(f'DURATION is {spec.duration:.0f} s; the limit is {LIMITS["max_duration_s"]:.0f} s.')
    ts = np.arange(0.0, min(spec.duration, LIMITS['max_duration_s']) + 1e-9, 0.02)
    pos = []
    for t in ts:
        try:
            p, yaw = spec.at(t)
        except Exception as error:               # noqa: BLE001
            errors.append(f'path({t:.2f}) raised {type(error).__name__}: {error}')
            break
        if not np.all(np.isfinite(p)) or (yaw is not None and not math.isfinite(yaw)):
            errors.append(f'path({t:.2f}) is not a finite number.')
            break
        pos.append(p)
    if errors:
        return {'errors': errors, 'warnings': warnings}
    pos = np.array(pos)
    dist = np.hypot(pos[:, 0], pos[:, 1])
    i = int(np.argmax(dist))
    if dist[i] > LIMITS['max_distance_m'] + 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {dist[i]:.2f} m from the takeoff spot '
                      f'(limit {LIMITS["max_distance_m"]:.1f} m).')
    i = int(np.argmin(pos[:, 2]))
    if pos[i, 2] < LIMITS['min_height_m'] - 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {pos[i, 2]:.2f} m high '
                      f'(lowest allowed {LIMITS["min_height_m"]:.2f} m; landing is added for you).')
    i = int(np.argmax(pos[:, 2]))
    if pos[i, 2] > LIMITS['max_height_m'] + 1e-9:
        errors.append(f'At t = {ts[i]:.1f} s the path is {pos[i, 2]:.2f} m high '
                      f'(highest allowed {LIMITS["max_height_m"]:.1f} m).')
    if len(pos) > 1:
        step = np.linalg.norm(np.diff(pos, axis=0), axis=1)
        jumps = step > 0.05                       # > 2.5 m/s between samples: a step, not a speed
        speed = step / 0.02
        if np.any(jumps):
            k = int(np.argmax(jumps))
            warnings.append(f'The path jumps by {step[k]:.2f} m at t = {ts[k + 1]:.1f} s (a step). '
                            'Fine for a step-response test; keep steps small.')
        smooth = np.where(jumps, 0.0, speed)
        k = int(np.argmax(smooth))
        if smooth[k] > LIMITS['warn_speed_m_s']:
            warnings.append(f'The path moves at {smooth[k]:.2f} m/s at t = {ts[k]:.1f} s. The flight stops '
                            'if the drone goes faster than 0.75 m/s.')
    return {'errors': errors, 'warnings': warnings,
            'distance_m': float(dist.max()), 'height_m': [float(pos[:, 2].min()), float(pos[:, 2].max())]}


# ---------------------------------------------------------------- reference
class FreeFlightReference:
    """Takeoff + the student's path + return + landing, as one reference in time."""

    def __init__(self, spec: PathSpec, initial_position, initial_yaw: float, start_time: float):
        self.spec = spec
        self.ground = np.asarray(initial_position, dtype=float).copy()
        self.yaw0 = float(initial_yaw)
        self.start_time = float(start_time)
        p_start, _ = spec.at(0.0)
        p_end, _ = spec.at(spec.duration)
        self.first = self._world(p_start)
        self.last = self._world(p_end)
        self.above = np.array([self.ground[0], self.ground[1], self.last[2]])
        # A minimum-jerk move over distance d in time T peaks at 1.875 d / T: size T so the peak
        # speed is MOVE_SPEED (LAND_SPEED going down).
        self.t_takeoff = max(2.5, 1.875 * np.linalg.norm(self.first - self.ground) / MOVE_SPEED)
        self.t_return = max(1.5, 1.875 * np.linalg.norm(self.above - self.last) / MOVE_SPEED)
        self.t_land = max(2.5, 1.875 * (self.above[2] - self.ground[2]) / LAND_SPEED)
        b = [self.t_takeoff, SETTLE_S, spec.duration, self.t_return, self.t_land]
        self.bounds = np.cumsum(b)
        self.total_duration = float(self.bounds[-1])

    def _world(self, p):
        return np.array([self.ground[0] + p[0], self.ground[1] + p[1], self.ground[2] + p[2]])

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

    def _pose(self, tau: float):
        """Position and yaw at flight time tau."""
        ph = self._phase(tau)
        if ph is PathPhase.ARMED_IDLE:
            return self.ground.copy(), self.yaw0
        if ph is PathPhase.COMPLETE:
            return self.ground.copy(), self._yaw(self.spec.duration)
        if ph is PathPhase.TAKEOFF:
            s = _min_jerk(tau / self.t_takeoff)
            return self.ground + (self.first - self.ground) * s, self.yaw0
        if ph is PathPhase.SETTLE:
            return self.first.copy(), self._yaw(0.0)
        if ph is PathPhase.PATH:
            t = tau - self.bounds[1]
            p, yaw = self.spec.at(t)
            return self._world(p), self.yaw0 if yaw is None else yaw
        if ph is PathPhase.RETURN:
            s = _min_jerk((tau - self.bounds[2]) / self.t_return)
            return self.last + (self.above - self.last) * s, self._yaw(self.spec.duration)
        s = _min_jerk((tau - self.bounds[3]) / self.t_land)
        return self.above + (self.ground - self.above) * s, self._yaw(self.spec.duration)

    def _yaw(self, t):
        yaw = self.spec.at(t)[1]
        return self.yaw0 if yaw is None else yaw

    def get_reference(self, current_time: float):
        from velocity_control_framework.interfaces import Reference
        tau = current_time - self.start_time
        h = 1e-3
        p, yaw = self._pose(tau)
        p1, y1 = self._pose(tau + h)
        p0, y0 = self._pose(tau - h)
        vel = np.clip((p1 - p0) / (2 * h), -VEL_CLIP, VEL_CLIP)
        yaw_rate = float(np.clip(math.remainder(y1 - y0, 2 * math.pi) / (2 * h), -1.0, 1.0))
        return Reference(position=p, velocity=vel, yaw=float(yaw), yaw_rate=yaw_rate,
                         timestamp=float(current_time))

    def preview(self, dt: float = 0.05):
        """Whole flight sampled for drawing: [[x, y, z], ...] relative to the takeoff spot."""
        return [(self._pose(t)[0] - self.ground).round(4).tolist()
                for t in np.arange(0.0, self.total_duration + 1e-9, dt)]


def _min_jerk(s: float) -> float:
    s = min(max(s, 0.0), 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)
