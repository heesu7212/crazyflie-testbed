"""MuJoCo physics backend for Crazyswarm2's simulator (crazyflie_sim).

Install as crazyflie_sim/backend/mujoco.py and set in server.yaml:
    sim:
      backend: mujoco

The firmware code (controller, power distribution) still runs in crazyflie_sim.
This file only replaces the physics: motor RPMs in, drone state out.

Settings (environment variables, so server.yaml needs no new keys):
    CF_MUJOCO_SCENE   path to the MuJoCo Menagerie Crazyflie scene.xml (required)
    CF_MUJOCO_MASS    override the body mass in kg (default: the model's 0.027 kg)
    CF_MUJOCO_VIEWER  1 to open MuJoCo's 3D viewer window
"""
from __future__ import annotations

import os
import time

import mujoco
import numpy as np
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from ..sim_data_types import Action, State  # noqa: F401  (Action for type reference)


def rpm_to_force(rpm):
    """Same motor model as Crazyswarm2's np backend (IMRCLab crazyflie-system-id)."""
    p = [2.55077341e-08, -4.92422570e-05, -1.51910248e-01]
    force_in_grams = np.polyval(p, rpm)
    return np.maximum(force_in_grams * 9.81 / 1000.0, 0)


class Backend:
    """Rigid-body physics, contacts and floor from MuJoCo."""

    def __init__(self, node: Node, names: list[str], states: list[State]):
        if len(names) != 1:
            raise RuntimeError('mujoco backend: only one Crazyflie is supported for now')
        self.node = node
        self.names = names
        self.clock_publisher = node.create_publisher(Clock, 'clock', 10)
        self.dt = 0.0005

        scene = os.environ.get('CF_MUJOCO_SCENE', '')
        if not scene or not os.path.exists(scene):
            raise RuntimeError('mujoco backend: set CF_MUJOCO_SCENE to the Menagerie '
                               'bitcraze_crazyflie_2/scene.xml')
        self.m = mujoco.MjModel.from_xml_path(scene)
        self.m.opt.timestep = self.dt
        self.body = self.m.body('cf2').id
        if os.environ.get('CF_MUJOCO_MASS'):
            self.m.body_mass[self.body] = float(os.environ['CF_MUJOCO_MASS'])
        self.d = mujoco.MjData(self.m)

        # same geometry as the np backend: x-configuration, thrust-to-torque ratio
        arm = 0.707106781 * 0.046
        t2t = 0.006
        self.B0 = np.array([
            [1, 1, 1, 1],
            [-arm, -arm, arm, arm],
            [-arm, arm, arm, -arm],
            [-t2t, t2t, -t2t, t2t],
        ])

        s = states[0]
        self.d.qpos[0:3] = s.pos
        self.d.qpos[3:7] = s.quat  # (w, x, y, z), same order as rowan
        mujoco.mj_forward(self.m, self.d)

        self.viewer = None
        if os.environ.get('CF_MUJOCO_VIEWER') == '1':
            from mujoco import viewer as mj_viewer
            self.viewer = mj_viewer.launch_passive(self.m, self.d)
            self._last_sync = 0.0

    def time(self) -> float:
        return self.d.time

    def step(self, states_desired: list[State], actions: list[Action]) -> list[State]:
        eta = self.B0 @ rpm_to_force(actions[0].rpm)
        R = self.d.xmat[self.body].reshape(3, 3)  # body -> world
        self.d.xfrc_applied[self.body, 0:3] = R @ np.array([0.0, 0.0, eta[0]])
        self.d.xfrc_applied[self.body, 3:6] = R @ eta[1:4]
        mujoco.mj_step(self.m, self.d)

        if self.viewer is not None and time.monotonic() - self._last_sync > 1 / 60:
            self.viewer.sync()
            self._last_sync = time.monotonic()

        clock_message = Clock()
        clock_message.clock = Time(seconds=self.time()).to_msg()
        self.clock_publisher.publish(clock_message)

        return [State(pos=self.d.qpos[0:3].copy(),
                      vel=self.d.qvel[0:3].copy(),          # world frame
                      quat=self.d.qpos[3:7].copy(),
                      omega=self.d.qvel[3:6].copy())]       # body frame, like the np backend

    def shutdown(self):
        if self.viewer is not None:
            self.viewer.close()
