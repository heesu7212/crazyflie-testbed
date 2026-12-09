# Testing your controller on the Crazyflie

You write one Python file: a controller that reads the drone's state and returns a
command. The testbed console flies it, first on a demo drone, then in the simulator,
then on the real Crazyflie, **with the same file**. It shows the flight live and keeps
every flight's data.

![Console during a flight](docs/img/console_fly.png)

## 1. Start the console

```bash
cd ~/crazyflie-testbed
python3 -m testbed_console
```

Your browser opens at http://localhost:8080. If it doesn't, open that address yourself.

## 2. Write your controller

Copy the template and give it your own name:

```bash
cp student_controllers/my_controller.py student_controllers/alice_lqr.py
```

Open the new file. Everything you need is in it:

- `make_controller(hover_thrust)` returns your controller.
- `reset()` clears your controller's memory (integrators, filters). It's called before each flight.
- `update(state, reference, dt)` runs about 50 times a second and returns
  `BodyRateThrustCommand(roll_rate, pitch_rate, yaw_rate, thrust)`.

| You get | Meaning |
| --- | --- |
| `state.position`, `state.velocity` | `[x, y, z]` in m and m/s, world frame |
| `state.roll`, `state.pitch`, `state.yaw` | radians (Crazyflie's legacy pitch sign) |
| `state.p`, `state.q`, `state.r` | body rotation rates, rad/s |
| `reference.position`, `reference.velocity`, `reference.yaw` | where the drone should be now |
| `dt` | seconds since the last call |

| You return | Meaning |
| --- | --- |
| `roll_rate`, `pitch_rate`, `yaw_rate` | body rates in rad/s; the drone's firmware tracks them |
| `thrust` | total thrust, 0 to 1; `hover_thrust` holds the drone in the air |

The file's first docstring line is the name shown in the console. Save the file and
fly again: the console always loads your latest version.

## 3. Fly, in this order

1. **Demo:** pick Demo, Connect, choose your controller and a flight path, then
   **Check controller** and **Fly**. The demo drone is a simple model that runs anywhere.
   Use it to catch bugs, not to judge performance.
2. **Simulator:** pick Simulator, **Start Crazyswarm2**, wait for `Logging to /odom` in
   the log, Connect, Fly. This runs the drone's real firmware code with MuJoCo physics.
3. **Real drone:** only after the simulator works, and with the lab supervisor. See
   [docs/real_drone.md](docs/real_drone.md).

Every flight uses the same program: take off from the ground with your controller, fly
the path (hover, or a circle), land, and check the landing. If the drone leaves the
safety box, tilts too far or the data gets stale, the flight stops.

## 4. Safety

- **Emergency stop** (or the **Esc** key) turns the motors off immediately. The drone falls.
- **Land now** hands the drone to its built-in controller, which lands it gently.
- Real drone: clear the area, keep a hand near Esc, and power-cycle the drone after any crash.

## 5. Look at your results

Open **Past flights**: each flight has its path on a map, x, y, z against the target,
the thrust, the tracking error (RMS and worst), and a **Download flight.csv** link with
every control step. All files are in `runs/`.

## Questions

- *The drone drifts or tilts the wrong way:* check the four `SIGN_` constants in the
  template. They are the Crazyflie conventions measured on the real drone.
- *It doesn't climb, or it shoots up:* the hover thrust is wrong for this backend. The
  console fills in the right default for each one.
- *My file isn't in the list:* it must be in `student_controllers/` and end in `.py`.
  Names starting with `_` are hidden.
