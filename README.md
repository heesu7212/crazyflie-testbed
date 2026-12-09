# Crazyflie testbed: one controller for simulation and the real drone

Goal: a student brings a Python controller (state in, command out) and tests it
quickly and safely, first in simulation and then on a real Crazyflie, **with the
same code**.

This repository holds the ROS 2 / Crazyswarm2 side of the UW–Madison Crazyflie
testbed (Fall 2026). The controller framework itself lives in a separate repository:
[Kl51Chris/drone-control-framework](https://github.com/Kl51Chris/drone-control-framework).

## For students: the testbed console

```bash
python3 -m testbed_console          # opens http://localhost:8080
```

Write one controller file in `student_controllers/`, then fly it from the browser:
demo drone, then Crazyswarm2 simulator, then the real drone, with the same file. The
console shows the flight live, has emergency stop and land buttons, and keeps every
flight's data. Guide: [STUDENTS.md](STUDENTS.md).

![Testbed console](docs/img/console_fly.png)

## Architecture

![Unified architecture](docs/img/architecture_unified.svg)

Detailed views: [simulation (SITL)](docs/img/architecture_sim.svg) ·
[real drone with motion capture](docs/img/architecture_real.svg)

- **Student controller:** decides the command from the drone's state. It can be Chris's
  framework (via `framework_backend/`) or the simple demo in `demo/`.
- **Crazyswarm2:** the hub. It delivers commands and reports the state (position, velocity,
  orientation, body rates), and provides takeoff, landing and emergency stop.
- **Simulator or real drone:** chosen by one setting. Nothing above it changes.

This follows the D-FaLL design (Beuchat, Coulson, Lygeros, *Hands-on Quadcopter Education
at all Levels*, IFAC 2020): Crazyswarm2 plays the Flying Agent Client, the student
controller is the Custom Controller, and the radio node can be swapped for a simulator.
See [docs/architecture.md](docs/architecture.md). Which firmware stages run, the exact
command format and the motor-output units are in [docs/firmware_and_units.md](docs/firmware_and_units.md).

Commands are body rates + total thrust on `cmd_vel_legacy`, with the firmware parameters
`flightmode.stabModeRoll` / `stabModePitch` = 0. Angle mode (= 1) is supported too.

## Folders

| Folder | What it is |
| --- | --- |
| [`testbed_console/`](testbed_console) | The student web console: pick demo, simulator or real drone; pick a controller and a path; fly; live map and plots; emergency stop and land now; past flights. Runs Chris's flight program (takeoff, path, landing check, safety, logging). Python standard library only. |
| [`student_controllers/`](student_controllers) | Student controller files. `my_controller.py` is a commented starter template. |
| [`sim_patch/`](sim_patch) | Fix for Crazyswarm2's simulator (crazyflie_sim 1.0.7): accepts low-level commands, publishes `odom`, uses the PID controller. Plus the angle/rate config files. |
| [`mujoco_backend/`](mujoco_backend) | MuJoCo as the simulator's physics engine (firmware code still runs as the brain). |
| [`framework_backend/`](framework_backend) | State provider + command adapter that connect Chris's framework to Crazyswarm2, and a script that flies his PID controller. |
| [`demo/`](demo) | Self-contained demo controller: hover, step, circle; angle or rate mode; sim or real. Flight-bag analysis. |
| [`tools/`](tools) | Motor diagnosis for the real drone (cflib). |
| [`docs/`](docs) | The website (GitHub Pages), architecture and real-drone notes. `docs/try/` is the in-browser demo (Pyodide); run `python3 tools/sync_web_demo.py` after changing `testbed_console/paths.py`, the template, the example paths or the 3D view. |

## Quick start (Ubuntu 22.04 / WSL2, ROS 2 Humble, Crazyswarm2 1.0.7 from apt)

```bash
# 1. simulator fix + config files (+ demo) into ~/testbed
bash sim_patch/install.sh            # undo: bash sim_patch/install.sh --undo

# 2. demo in the default simulator
ros2 launch crazyflie launch.py backend:=sim mocap:=False rviz:=True teleop:=False \
     crazyflies_yaml_file:=$HOME/testbed/testbed_rate.yaml          # window 1
python3 ~/testbed/testbed_demo.py --mode rate --scenario circle       # window 2
```

MuJoCo physics: see [`mujoco_backend/README.md`](mujoco_backend/README.md).
Chris's controller through Crazyswarm2, sim and real: see [`framework_backend/README.md`](framework_backend/README.md).
Real drone: [`docs/real_drone.md`](docs/real_drone.md).

## Status (Dec 2026)

| | Result |
| --- | --- |
| Demo controller, default simulator (angle + rate) | Works |
| Chris's PID through Crazyswarm2, MuJoCo simulator, over ROS | Works (circle) |
| Chris's full production flight (his takeoff, hover/circle, landing check), MuJoCo simulator | Works offline; ready to run over ROS |
| Chris's full production flight on the real drone through Crazyswarm2 | Code ready (`--backend cpp`), not flown yet |
| Real drone, onboard controller tracking our reference (`--onboard`) | Hover and circle work |
| Real drone, our own controller via `cmd_vel_legacy` | Fails: tilts > 30° about 0.4 s after hand-over |
| Console, demo drone: Chris's PID and the starter template, free paths (path files and waypoints), land now, emergency stop | Works (tested in a browser) |
| Console with the Crazyswarm2 simulator or the real drone | Code ready, not run over ROS yet |
| Motion capture | Not connected yet |

Hover thrust differs between models: default simulator about 49,400 raw, MuJoCo
(0.027 kg) about 43,100, real Crazyflie 2.1 Brushless about 32,400. Matching the
simulator to the real drone is the next step.

## Credits

- `sim_patch/crazyflie_server.py` and `crazyflie_sil.py` are modified from
  [Crazyswarm2](https://github.com/IMRCLab/crazyswarm2) (MIT License), see
  [`sim_patch/LICENSE-crazyswarm2`](sim_patch/LICENSE-crazyswarm2).
- `mujoco_backend/mujoco.py` reuses the motor model of Crazyswarm2's numpy backend.
- The Crazyflie model comes from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
  and is downloaded separately.
