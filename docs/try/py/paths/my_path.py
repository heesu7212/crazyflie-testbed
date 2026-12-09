"""My path: a slow figure eight (template).

A path is a function of time. Copy this file, change path(t), and pick it
under "Flight path" in the console.

The rules:
- DURATION: how many seconds your path lasts (at most 120).
- path(t): for t from 0 to DURATION, return (x, y, z) in metres, or
  (x, y, z, yaw) with yaw in radians.
  x and y are measured from the spot where the drone took off.
  z is the height above the floor.
- Stay within 1.0 m of the takeoff spot and between 0.15 m and 1.0 m high.
- Takeoff (to path(0)) and landing (after path(DURATION)) are added for you.
- The console checks the path and draws it in the 3D view before you fly.
"""
import math

DURATION = 20.0     # seconds

SIZE = 0.4          # metres
HEIGHT = 0.4        # metres
PERIOD = 10.0       # seconds for one figure eight


def path(t):
    w = 2 * math.pi / PERIOD
    x = SIZE * math.sin(w * t)
    y = SIZE * math.sin(w * t) * math.cos(w * t)
    return (x, y, HEIGHT)
