"""Step in x: hover, then jump the target 0.3 m forward (step response)."""

DURATION = 12.0
STEP_AT = 4.0       # seconds
STEP = 0.3          # metres


def path(t):
    x = STEP if t >= STEP_AT else 0.0
    return (x, 0.0, 0.4)
