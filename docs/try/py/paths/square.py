"""Square: 0.5 m sides at 0.4 m height, stopping at each corner."""

CORNERS = [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5), (0.0, 0.5), (0.0, 0.0)]
HEIGHT = 0.4
SIDE_TIME = 4.0     # seconds per side

DURATION = SIDE_TIME * (len(CORNERS) - 1)


def path(t):
    i = min(int(t // SIDE_TIME), len(CORNERS) - 2)
    s = (t - i * SIDE_TIME) / SIDE_TIME
    s = s * s * (3 - 2 * s)                 # ease in and out
    (x0, y0), (x1, y1) = CORNERS[i], CORNERS[i + 1]
    return (x0 + (x1 - x0) * s, y0 + (y1 - y0) * s, HEIGHT)
