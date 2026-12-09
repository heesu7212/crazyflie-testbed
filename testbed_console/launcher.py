"""Starts and stops the Crazyswarm2 server for the console (the old 'window 1')."""
from __future__ import annotations

import os
import signal
import subprocess
import threading
from pathlib import Path


class Crazyswarm2Launcher:
    def __init__(self, log, crazyflies_yaml: Path, mujoco_scene: Path):
        self._log = log
        self.crazyflies_yaml = crazyflies_yaml
        self.mujoco_scene = mujoco_scene
        self._proc = None
        self.backend = None

    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def status(self):
        return {'running': self.running(), 'backend': self.backend if self.running() else None,
                'crazyflies_yaml': str(self.crazyflies_yaml)}

    def start(self, backend: str, mujoco_viewer: bool = False) -> None:
        if self.running():
            raise RuntimeError('Crazyswarm2 is already running; stop it first')
        if backend not in ('sim', 'cpp', 'cflib'):
            raise ValueError('backend must be sim, cpp or cflib')
        if not self.crazyflies_yaml.is_file():
            raise FileNotFoundError(f'config not found: {self.crazyflies_yaml} '
                                    '(run sim_patch/install.sh first)')
        cmd = ['ros2', 'launch', 'crazyflie', 'launch.py', f'backend:={backend}', 'mocap:=False',
               'rviz:=False', 'teleop:=False', f'crazyflies_yaml_file:={self.crazyflies_yaml}']
        env = dict(os.environ)
        if backend == 'sim' and self.mujoco_scene.is_file():
            env['CF_MUJOCO_SCENE'] = str(self.mujoco_scene)
            env['CF_MUJOCO_VIEWER'] = '1' if mujoco_viewer else '0'
        try:
            self._proc = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE,
                                          stderr=subprocess.STDOUT, text=True, bufsize=1,
                                          start_new_session=True)
        except FileNotFoundError as error:
            raise RuntimeError('ros2 not found: open the console from a terminal where ROS 2 is '
                               'sourced (source /opt/ros/humble/setup.bash)') from error
        self.backend = backend
        self._log(f'[cs2] starting: {" ".join(cmd)}')
        threading.Thread(target=self._pump, args=(self._proc,), daemon=True).start()

    def _pump(self, proc):
        for line in proc.stdout:
            line = line.rstrip()
            if line and 'High latency' not in line:
                self._log('[cs2] ' + line[-220:])
        self._log(f'[cs2] stopped (exit code {proc.poll()})')

    def stop(self) -> None:
        if not self.running():
            return
        try:
            os.killpg(self._proc.pid, signal.SIGINT)
            self._proc.wait(timeout=8)
        except Exception:
            os.killpg(self._proc.pid, signal.SIGKILL)
        self._proc = None
        self.backend = None
