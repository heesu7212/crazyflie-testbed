"""Circle: radius 0.3 m around the takeoff spot, two laps."""
import math

DURATION = 24.0
RADIUS = 0.3
HEIGHT = 0.4
PERIOD = 12.0       # seconds per lap


def path(t):
    w = 2 * math.pi / PERIOD
    return (RADIUS * math.cos(w * t), RADIUS * math.sin(w * t), HEIGHT)
