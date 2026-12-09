# Testing your controller on the Crazyflie

You write one Python file: a controller that reads the drone's state and returns a
command. The testbed console flies it, first on a demo drone, then in the simulator,
then on the real Crazyflie, **with the same file**. It shows the flight live and keeps
every flight's data.

![Console during a flight](docs/img/console_fly.png)

## 0. Try it in your browser first

Open **https://heesu7212.github.io/crazyflie-testbed/try/**. Nothing to install: edit the
template under *Controller*, pick or write a path under *Path*, press **Run**, and watch
the flight in 3D with the x, y and height plots. It is the console's demo drone running in
your browser. **Download** saves your file; bring it to the lab computer and open it with
**Edit** in the console (sections 1 to 4 below) for the simulator and the real drone.

The browser version has the starter template but not Chris's PID (his code is not
published). numpy and scipy work there if you import them.

## 1. Start the console

```bash
cd ~/crazyflie-testbed
python3 -m testbed_console
```

Your browser opens at http://localhost:8080. If it doesn't, open that address yourself.

## 2. Write your controller

Press **Edit** next to *Controller* in the console. The selected controller opens in an
editor (Chris's PID has no file, so it opens the template). Then either:

- edit it there, give it your own file name (for example `alice_lqr`), and press **Save and check**, or
- press **Load a .py file…** to bring in a file from your computer, then **Save and check**.

Or do it by hand: copy the template in the terminal and edit it in any editor.

  ```bash
  cp student_controllers/my_controller.py student_controllers/alice_lqr.py
  ```

Every way ends up as a file in `student_controllers/`. *Save and check* first looks for Python
syntax errors (it tells you the line), then loads your controller and runs one test update
without flying. Saving only works in a browser on the computer running the
console, because the console runs these files as Python.

Open the file. Everything you need is in it:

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

## 3. Choose a path

The path is up to you. Under **Flight path** in the console:

- **A path file** in `student_paths/`. The examples (`hover`, `circle`, `square`, `step_x`)
  are ordinary files like yours. Press **Edit** next to *Path* to change one or to load a
  file from your computer. A path file has two things:

  ```python
  DURATION = 20.0            # seconds

  def path(t):               # t goes from 0 to DURATION
      return (x, y, z)       # metres; or (x, y, z, yaw) with yaw in radians
  ```

  x and y are measured from where the drone takes off; z is the height above the floor.
- **Waypoints**: type points in the table (x, y, z, and the seconds to get to each point
  from the one before). The drone moves smoothly between them and stops at each one.

You don't write takeoff or landing. The console flies up to where your path starts, waits
1 s, runs your path, comes back above the takeoff spot and lands.

Before you fly, the console checks the path and draws the whole flight in the 3D view as a
dashed line. It refuses a path that goes more than **1.0 m** from the takeoff spot, lower
than **0.15 m** or higher than **1.0 m**, or longer than **120 s**. It warns (but lets you
fly) when the path jumps (a step) or moves faster than 0.5 m/s; the flight stops if the
drone itself goes over 0.75 m/s. The path file's code, or the waypoints, are saved with
every flight.

## 4. Fly, in this order

1. **Demo:** pick Demo, Connect, choose your controller and a path, then
   **Fly**. The demo drone is a simple model that runs anywhere.
   Use it to catch bugs, not to judge performance.
2. **Simulator:** pick Simulator, **Start Crazyswarm2**, wait for `Logging to /odom` in
   the log, Connect, Fly. This runs the drone's real firmware code with MuJoCo physics.
3. **Real drone:** only after the simulator works, and with the lab supervisor. See
   [docs/real_drone.md](docs/real_drone.md).

While it flies, the console shows the drone in 3D (drag to rotate, scroll to zoom) with its
trail and the planned path, plus live x, y and height plots. The log is under **Log**.

Every flight uses the same program (Chris's): your controller flies the whole thing, from
takeoff through your path to landing, and the landing is checked at the end. If the drone
leaves the safety box, tilts too far or the data gets stale, the flight stops.

## 5. Safety

- **Emergency stop** (or the **Esc** key) turns the motors off immediately. The drone falls.
- **Land now** hands the drone to its built-in controller, which lands it gently.
- Real drone: clear the area, keep a hand near Esc, and power-cycle the drone after any crash.

## 6. Look at your results

Open **Past flights**: each flight has a 3D replay (drag the slider or press **Replay**), x, y, z against the target,
the thrust, the tracking error (RMS and worst), and a **Download flight.csv** link with
every control step. All files are in `runs/`.

## Questions

- *The drone drifts or tilts the wrong way:* check the four `SIGN_` constants in the
  template. They are the Crazyflie conventions measured on the real drone.
- *It doesn't climb, or it shoots up:* the hover thrust is wrong for this backend. The
  console fills in the right default for each one; change it under **Settings**.
- *My file isn't in the list:* it must be in `student_controllers/` and end in `.py`. Reload the page after adding a file by hand.
- *Saving says "only from the computer running the console":* you opened the console from another computer (`--lan`). Save on the lab computer, or copy the file there.
  Names starting with `_` are hidden.
