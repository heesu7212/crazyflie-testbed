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
        self._status_lock = threading.Lock()
        self._supervisor_info: int | None = None
        self.battery_voltage: float | None = None
        if backend != 'sim':  # the simulator publishes no status topic
            from crazyflie_interfaces.msg import Status
            self.node.create_subscription(Status, f'/{cf_name}/status', self._on_status, 10)

    # ---- firmware supervisor (real drone) --------------------------------
    # Bits of crazyflie_interfaces/Status.supervisor_info (same as cflib's supervisor).
    SUPERVISOR_BITS = {
        'can_be_armed': 1, 'is_armed': 2, 'auto_arm': 4, 'can_fly': 8, 'is_flying': 16,
        'is_tumbled': 32, 'is_locked': 64, 'is_crashed': 128, 'hl_control_active': 256,
        'hl_traj_finished': 512, 'hl_control_disabled': 1024,
    }

    def _on_status(self, msg) -> None:
        with self._status_lock:
            self._supervisor_info = int(msg.supervisor_info)
            self.battery_voltage = float(msg.battery_voltage)

    def supervisor_status(self) -> dict[str, bool]:
        """Supervisor flags in the same format as the framework's cflib backend."""
        with self._status_lock:
            info = self._supervisor_info
        if info is None:
            raise RuntimeError(f'No /{self.cf_name}/status received yet. Set '
                               'default_topics: status: frequency: 10 in crazyflies.yaml.')
        return {name: bool(info & bit) for name, bit in self.SUPERVISOR_BITS.items()}

    def request_arming(self, timeout_s: float = 1.5) -> None:
        """Arm and wait until the firmware confirms is_armed and can_fly (like the cflib runner).

        The simulator has no supervisor, so this is a no-op there."""
        if self.backend == 'sim':
            return
        before = self.supervisor_status()
        faults = [n for n in ('is_tumbled', 'is_locked', 'is_crashed') if before[n]]
        if not before['can_be_armed'] or faults or before['hl_control_active']:
            raise RuntimeError(f'unsafe pre-arm supervisor state: {before}; faults={faults}. '
                               'Power-cycle the drone after a tumble or crash.')
        self.arm(True)
        deadline = time.monotonic() + timeout_s
        status = before
        while time.monotonic() < deadline:
            time.sleep(0.05)
            status = self.supervisor_status()
            if status['is_armed'] and status['can_fly']:
                print(f'[ARM] Firmware confirmed flight readiness: {status}')
                return
        try:
            self.arm(False)
        finally:
            raise RuntimeError(f'arming not confirmed within {timeout_s} s: {status}')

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
