"""One ROS 2 node, shared by the Crazyswarm2 state provider and command adapter.

The framework's runner is a plain Python loop, so the ROS node spins in a
background thread. The connection also exposes Crazyswarm2's flight services
(arm, takeoff, land, notify_setpoints_stop, emergency) for the runner.

Works with every Crazyswarm2 backend: sim (patched), cpp and cflib.
Requirement for body-rate control: flightmode.stabModeRoll and
flightmode.stabModePitch = 0 in crazyflies.yaml (e.g. testbed_rate.yaml).
"""
from __future__ import annotations

import threading
import time


class Crazyswarm2Connection:
    def __init__(self, cf_name: str = 'cf231', backend: str = 'cpp',
                 node_name: str = 'velocity_control_framework') -> None:
        import rclpy
        from rclpy.executors import MultiThreadedExecutor

        if backend not in ('cpp', 'sim', 'cflib'):
            raise ValueError("backend must be 'cpp', 'sim' or 'cflib'")
        self.cf_name = cf_name
        self.backend = backend
        if not rclpy.ok():
            rclpy.init()
        self._owns_rclpy = True
        self.node = rclpy.create_node(node_name)
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()
        self._clients = {}

    # ---- Crazyswarm2 flight services ------------------------------------
    def _client(self, srv_type, name: str):
        if name not in self._clients:
            self._clients[name] = self.node.create_client(srv_type, f'/{self.cf_name}/{name}')
        return self._clients[name]

    def _call(self, srv_type, name: str, request, timeout: float = 2.0):
        cli = self._client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'Crazyswarm2 service /{self.cf_name}/{name} is not available. '
                               'Is the Crazyswarm2 server (window 1) running?')
        future = cli.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            time.sleep(0.005)
        if not future.done():
            raise RuntimeError(f'Crazyswarm2 service /{self.cf_name}/{name} timed out')
        return future.result()

    @staticmethod
    def _duration(seconds: float):
        from builtin_interfaces.msg import Duration
        sec = int(seconds)
        return Duration(sec=sec, nanosec=int((seconds - sec) * 1e9))

    def arm(self, arm: bool = True) -> None:
        """Brushless drones only. The simulator needs no arming."""
        if self.backend == 'sim':
            return
        from crazyflie_interfaces.srv import Arm
        self._call(Arm, 'arm', Arm.Request(arm=arm))

    def takeoff(self, height: float, duration: float) -> None:
        from crazyflie_interfaces.srv import Takeoff
        self._call(Takeoff, 'takeoff',
                   Takeoff.Request(height=height, duration=self._duration(duration)))

    def land(self, height: float = 0.04, duration: float = 2.5) -> None:
        from crazyflie_interfaces.srv import Land
        self._call(Land, 'land', Land.Request(height=height, duration=self._duration(duration)))

    def hand_back(self, remain_valid_ms: int = 100) -> None:
        """Give control back to the built-in high-level commander (call before land)."""
        from crazyflie_interfaces.srv import NotifySetpointsStop
        self._call(NotifySetpointsStop, 'notify_setpoints_stop',
                   NotifySetpointsStop.Request(remain_valid_millisecs=remain_valid_ms))

    def emergency(self) -> None:
        from std_srvs.srv import Empty
        self._call(Empty, 'emergency', Empty.Request())

    def close(self) -> None:
        import rclpy
        self._executor.shutdown()
        self._thread.join(timeout=2.0)  # stop the spin thread first, or C++ aborts at exit
        self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.shutdown()
