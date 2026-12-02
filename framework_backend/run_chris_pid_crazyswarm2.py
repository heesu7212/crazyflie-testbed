"""Fly Chris's OuterLoopPIDController through Crazyswarm2 (sim or real drone).

Run from the drone-control-framework folder, with the Crazyswarm2 server running
(rate mode: testbed_rate.yaml). Not inside Chris's .venv (needs ROS's Python).

    python3 run_chris_pid_crazyswarm2.py --backend sim --scenario circle --eq-thrust 0.663

Sequence: (arm) -> Crazyswarm2 built-in takeoff -> Chris's controller for
--duration seconds -> hand back -> built-in landing.
"""
import argparse
import math
import time
from dataclasses import replace

import numpy as np

from velocity_control_framework.backends.crazyswarm2_command_adapter import Crazyswarm2CommandAdapter
from velocity_control_framework.backends.crazyswarm2_connection import Crazyswarm2Connection
from velocity_control_framework.backends.crazyswarm2_state_provider import Crazyswarm2StateProvider
from velocity_control_framework.controllers.outer_loop_pid import (
    OuterLoopPIDConfig, OuterLoopPIDController)
from velocity_control_framework.interfaces import Reference


def reference(scenario, tau, start, height):
    x0, y0 = start
    if scenario == 'hover':
        return np.array([x0, y0, height]), np.zeros(3)
    if scenario == 'step':
        if 3.0 <= tau < 9.0:
            return np.array([x0 + 0.3, y0, height + 0.1]), np.zeros(3)
        return np.array([x0, y0, height]), np.zeros(3)
    w = 2 * math.pi / 10.0
    r = 0.3 * min(1.0, tau / 2.0)
    pos = np.array([x0 + r * math.cos(w * tau) - r, y0 + r * math.sin(w * tau), height])
    vel = np.array([-r * w * math.sin(w * tau), r * w * math.cos(w * tau), 0.0])
    return pos, vel


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cf', default='cf231')
    ap.add_argument('--backend', choices=['sim', 'cpp', 'cflib'], required=True)
    ap.add_argument('--scenario', choices=['hover', 'step', 'circle'], default='hover')
    ap.add_argument('--height', type=float, default=0.5)
    ap.add_argument('--duration', type=float, default=14.0)
    ap.add_argument('--eq-thrust', type=float, required=True,
                    help='normalized hover thrust: np sim 0.788, MuJoCo 0.663, real cf21bl ~0.45')
    ap.add_argument('--max-dist', type=float, default=1.0)
    ap.add_argument('--max-tilt-deg', type=float, default=30.0)
    args = ap.parse_args()

    conn = Crazyswarm2Connection(args.cf, backend=args.backend)
    log = conn.node.get_logger()
    provider = Crazyswarm2StateProvider(conn)
    adapter = Crazyswarm2CommandAdapter(conn)
    eq = args.eq_thrust
    cfg = replace(OuterLoopPIDConfig.stage5_hardware_candidate(), equilibrium_thrust=eq,
                  min_thrust=max(0.0, eq - 0.045), max_thrust=min(1.0, eq + 0.045))
    ctrl = OuterLoopPIDController(cfg)

    provider.start()
    log.info('state OK')
    try:
        conn.arm(True)
        log.info(f'taking off to {args.height} m (Crazyswarm2 built-in)')
        conn.takeoff(args.height, 2.5)
        time.sleep(4.0)
        s0 = provider.get_state()
        start = (float(s0.position[0]), float(s0.position[1]))
        log.info(f'handing over to Chris\'s controller: {args.scenario}')
        t0 = last = time.monotonic()
        while True:
            now = time.monotonic()
            tau = now - t0
            if tau > args.duration:
                log.info('finished')
                break
            st = provider.get_state()
            if (math.hypot(st.position[0] - start[0], st.position[1] - start[1]) > args.max_dist
                    or max(abs(st.roll), abs(st.pitch)) > math.radians(args.max_tilt_deg)):
                log.error('SAFETY limit: landing')
                break
            pos, vel = reference(args.scenario, tau, start, args.height)
            cmd = ctrl.update(st, Reference(position=pos, velocity=vel), max(1e-3, now - last))
            last = now
            adapter.send(cmd)
            time.sleep(0.01)
    except KeyboardInterrupt:
        log.warn('Ctrl+C: landing')
    finally:
        conn.hand_back()
        conn.land()
        time.sleep(3.5)
        conn.arm(False)
        provider.stop()
        log.info('done')
        conn.close()


if __name__ == '__main__':
    main()
