"""CommandAdapter that sends body-rate + thrust commands through Crazyswarm2.

Drop-in replacement for CrazyflieCommandAdapter. Publishes on <cf>/cmd_vel_legacy.
The firmware receives the same setpoint as with CrazyflieCommandAdapter
(see crazyswarm2_conversions.py), provided crazyflies.yaml sets
    firmware_params:
      flightmode:
        stabModeRoll: 0
        stabModePitch: 0
"""
from __future__ import annotations

from velocity_control_framework.interfaces import BodyRateThrustCommand

from .crazyswarm2_connection import Crazyswarm2Connection
from .crazyswarm2_conversions import command_to_twist_values


class Crazyswarm2CommandAdapter:
    def __init__(self, connection: Crazyswarm2Connection) -> None:
        from geometry_msgs.msg import Twist
        self._Twist = Twist
        self._conn = connection
        self._pub = connection.node.create_publisher(
            Twist, f'/{connection.cf_name}/cmd_vel_legacy', 10)
        self._unlocked = False

    def _publish(self, lin_x: float, lin_y: float, lin_z: float, ang_z: float) -> None:
        m = self._Twist()
        m.linear.x, m.linear.y, m.linear.z = float(lin_x), float(lin_y), float(lin_z)
        m.angular.z = float(ang_z)
        self._pub.publish(m)

    def send(self, command: BodyRateThrustCommand) -> None:
        if not self._unlocked:
            # The firmware ignores RPYT thrust until it has seen one zero-thrust packet
            # (thrust lock). Crazyswarm2's cflib backend does this itself; cpp does not.
            self._publish(0.0, 0.0, 0.0, 0.0)
            self._unlocked = True
        lin_x, lin_y, lin_z, ang_z = command_to_twist_values(
            command.roll_rate, command.pitch_rate, command.yaw_rate, command.thrust,
            backend=self._conn.backend)
        self._publish(lin_x, lin_y, lin_z, ang_z)

    def stop(self) -> None:
        """Stop producing thrust (motors off). To land instead, use connection.hand_back() + land()."""
        for _ in range(3):
            self._publish(0.0, 0.0, 0.0, 0.0)
        self._unlocked = False
