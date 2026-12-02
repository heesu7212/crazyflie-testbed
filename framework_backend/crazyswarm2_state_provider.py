"""StateProvider that reads the drone's state from Crazyswarm2 topics.

Drop-in replacement for CrazyflieStateProvider: same DroneState units and
sign conventions (see crazyswarm2_conversions.py).

Sources:
    <cf>/odom  (nav_msgs/Odometry): position, world velocity, orientation.
               Real drone: enable `default_topics: odom` in crazyflies.yaml.
               Patched simulator: always published, including body rates.
    <cf>/rates (crazyflie_interfaces/LogDataGeneric), real drone only, optional:
               body rates p, q, r. Add to crazyflies.yaml:
                   firmware_logging:
                     custom_topics:
                       rates:
                         frequency: 100
                         vars: ["stateEstimateZ.rateRoll", "stateEstimateZ.ratePitch",
                                "stateEstimateZ.rateYaw"]
               (The real drone's odom has no body rates.)
"""
from __future__ import annotations

import threading
import time

import numpy as np

from velocity_control_framework.estimators import PassthroughStateEstimator
from velocity_control_framework.interfaces import (
    DroneState,
    EstimatedState,
    MeasuredState,
    StateEstimator,
)

from .crazyswarm2_connection import Crazyswarm2Connection
from .crazyswarm2_conversions import (
    body_rates_from_log,
    body_rates_from_omega,
    quaternion_to_framework_attitude,
)


class Crazyswarm2StateProvider:
    def __init__(self, connection: Crazyswarm2Connection,
                 state_estimator: StateEstimator | None = None,
                 use_rates_topic: bool | None = None) -> None:
        self._conn = connection
        self._state_estimator = state_estimator or PassthroughStateEstimator()
        # Real drones need the custom 'rates' topic for p, q, r; the patched sim has them in odom.
        self._use_rates_topic = (connection.backend != 'sim') if use_rates_topic is None \
            else use_rates_topic
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._latest: DroneState | None = None
        self._rates = (0.0, 0.0, 0.0)
        self._got_rates = False
        self._subs = []

    def start(self, timeout: float = 2.0) -> None:
        from nav_msgs.msg import Odometry
        node, cf = self._conn.node, self._conn.cf_name
        self._ready.clear()
        self._subs.append(node.create_subscription(Odometry, f'/{cf}/odom', self._on_odom, 10))
        if self._use_rates_topic:
            from crazyflie_interfaces.msg import LogDataGeneric
            self._subs.append(node.create_subscription(
                LogDataGeneric, f'/{cf}/rates', self._on_rates, 10))
        if not self._ready.wait(timeout):
            self.stop()
            raise RuntimeError(f'No state on /{cf}/odom within {timeout} s. Is the Crazyswarm2 '
                               'server running, and is default_topics: odom enabled?')
        if self._use_rates_topic:
            time.sleep(0.2)
            if not self._got_rates:
                node.get_logger().warn(
                    f'No /{cf}/rates topic: p, q, r will be 0. Add the custom_topics '
                    'block from crazyswarm2_state_provider.py to crazyflies.yaml.')

    def _on_rates(self, msg) -> None:
        if len(msg.values) >= 3:
            with self._lock:
                self._rates = body_rates_from_log(*msg.values[:3])
                self._got_rates = True

    def _on_odom(self, msg) -> None:
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
        roll, pitch, yaw = quaternion_to_framework_attitude(q.w, q.x, q.y, q.z)
        with self._lock:
            if self._use_rates_topic:
                pr, qr, rr = self._rates
            else:
                w = msg.twist.twist.angular
                pr, qr, rr = body_rates_from_omega(w.x, w.y, w.z)
        estimated = EstimatedState(
            position=np.array([p.x, p.y, p.z], dtype=np.float64),
            velocity=np.array([v.x, v.y, v.z], dtype=np.float64),
            roll=roll, pitch=pitch, yaw=yaw,
            timestamp=time.monotonic(),
            p=pr, q=qr, r=rr,
        )
        state = self._state_estimator.estimate(estimated, MeasuredState())
        with self._lock:
            self._latest = state
        self._ready.set()

    def get_state(self) -> DroneState:
        with self._lock:
            if self._latest is None:
                raise RuntimeError('No Crazyswarm2 state has been received yet')
            s = self._latest
            return DroneState(position=s.position.copy(), velocity=s.velocity.copy(),
                              roll=s.roll, pitch=s.pitch, yaw=s.yaw, timestamp=s.timestamp,
                              p=s.p, q=s.q, r=s.r)

    def stop(self) -> None:
        for sub in self._subs:
            self._conn.node.destroy_subscription(sub)
        self._subs = []
