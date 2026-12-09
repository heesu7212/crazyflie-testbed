# testbed_console

Local web console for flying student controllers. Students: see [../STUDENTS.md](../STUDENTS.md).

```bash
python3 -m testbed_console [--framework ~/drone-control-framework] [--port 8080] [--lan]
```

| Option | Default | Meaning |
| --- | --- | --- |
| `--framework` | `~/drone-control-framework` | Chris's framework (controller interface, flight program, runner, logger) |
| `--controllers` | `student_controllers/` | folder scanned for controller files |
| `--paths` | `student_paths/` | folder scanned for path files (`DURATION` + `path(t)`) |
| `--runs` | `runs/` | flight logs (Chris's FlightLogger format) |
| `--config` | `~/testbed/testbed_rate.yaml` | crazyflies.yaml used by **Start Crazyswarm2** |
| `--mujoco-scene` | `~/mujoco_menagerie/bitcraze_crazyflie_2/scene.xml` | MuJoCo model for the simulator |
| `--cf` | `cf231` | drone name |
| `--lan` | off | also accept other devices on the network (like D-FaLL's web interface) |

Run it from a terminal where ROS 2 is sourced, with ROS's Python (not a .venv), when you
use the simulator or the real drone. The demo backend needs only numpy.

## Files

| File | Role |
| --- | --- |
| `session.py` | Loads the controller, runs Chris's `ProductionFlightProgram` with `UniversalRunner` and `FlightLogger`, land now, emergency stop, telemetry |
| `backends.py` | demo / sim / cpp / cflib behind one interface; the ROS ones use `framework_backend/` |
| `demo_sim.py` | Offline demo drone with the real command and sign chain |
| `launcher.py` | Starts and stops `ros2 launch crazyflie launch.py` |
| `server.py` | HTTP API (standard library) |
| `web/index.html` | The page: controls, live plots, past flights |
| `web/app/scene3d.js` | 3D view and replay (MuJoCo-style sky and checker floor, Crazyflie-sized model) |
| `web/vendor/` | three.js 0.160.1 and OrbitControls, bundled so the console works offline (MIT, `THREE_LICENSE`) |

## Defaults for hover thrust (normalized)

| Backend | Value | Why |
| --- | --- | --- |
| demo | 0.448 | demo drone hovers at 32,400 raw, like the real drone |
| sim | 0.663 | Crazyswarm2 simulator with the MuJoCo backend; use 0.788 with the default numpy physics |
| cpp / cflib | 0.448 | measured on our Crazyflie 2.1 Brushless (32,400 raw) |

## Land now

The console stops the student controller, calls `notify_setpoints_stop` and the
built-in `land`, waits until the drone is down, then cuts thrust and disarms.
Emergency stop turns the motors off at once.

`paths.py` turns a path (a file's `path(t)`, or waypoints) into the flight reference: takeoff to the path's start, the path, return above the takeoff spot, landing. It also checks the path against `LIMITS` before every flight. The flight itself is Chris's `ProductionFlightProgram` with only the reference replaced, so his safety envelope and landing check still apply.
