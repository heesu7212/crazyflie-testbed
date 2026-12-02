# Architecture

![Unified architecture](img/architecture_unified.svg)

## The loop (100 Hz)

1. Crazyswarm2 sends the drone's **state** to the controller: position, velocity
   (world frame), orientation, body rates.
2. The controller sends a **command** back: roll, pitch and yaw rates + total thrust.
3. Crazyswarm2 delivers it:
   - **Simulator:** the firmware's own control code (controller + motor mixing) turns it
     into motor speeds m1–m4, and the physics engine (numpy dynamics or MuJoCo) moves the
     drone. The new state goes back to the firmware code (fast inner loop) and to the
     controller (outer loop).
   - **Real drone:** sent over the Crazyradio; the onboard firmware does the same.
4. Repeat.

## Simulation (SITL)

![Simulation](img/architecture_sim.svg)


## Real drone with motion capture

![Real drone](img/architecture_real.svg)


Motion capture is not connected yet; today the real drone uses its onboard estimate
(Flow deck).

## Comparison with D-FaLL

Beuchat, Coulson, Lygeros, *Hands-on Quadcopter Education at all Levels*, IFAC 2020.

| D-FaLL | This testbed |
| --- | --- |
| Flying Agent Client (hub) | Crazyswarm2 |
| Custom Controller | Student controller (Chris's framework or `demo/`) |
| Default Controller | Firmware high-level commander (takeoff, landing, hand-back) |
| Radio node, swappable for a simulation node (paper, Section 3) | Crazyswarm2 backend: `cpp` (real) or `sim` (firmware code + MuJoCo) |
| Mocap Data Stream | Motive → NatNet → converter |
| Onboard estimate over the radio | Flow deck estimate, as used today |
| Web interface | Planned |

## What the simulator does and does not include

Crazyswarm2's simulator runs part of the real firmware: the high-level planner
(takeoff/landing), the controllers and the motor mixing. It does not simulate the
sensors, the state estimator, the supervisor (arming, tumble lock) or the radio, so the
controller gets the exact state. CrazySim (separate project) runs the whole firmware with
Gazebo if estimator effects are needed.

## Command conventions

`framework_backend/crazyswarm2_conversions.py` documents the full derivation. In short:
the firmware receives the same setpoint as Chris's cflib adapter
(`send_setpoint_manual`, rate mode). Crazyswarm2's cpp and cflib backends flip the pitch
sign of `cmd_vel_legacy` differently (cflib's `send_setpoint` negates pitch), so the
adapter takes the backend as an argument.
