# Crazyswarm2 simulator fix (crazyflie_sim 1.0.7)

Out of the box, Crazyswarm2's simulator could take off and land, but a student
controller could not be tested in it:

1. Its `cmd_vel_legacy` handler was empty, so low-level commands (roll, pitch,
   yaw rate, thrust) were ignored.
2. It did not publish the drone's state (`odom`), so a controller had nothing to read.

This patch fixes both:

- `cmd_vel_legacy` flies the simulated drone, with the same conversion as the real-drone
  (cpp) server and the same logic as the firmware's RPYT commander. Angle or rate mode comes
  from `flightmode.stabModeRoll` / `stabModePitch` in the config (1 = angle, 0 = rate).
- The simulator publishes `<name>/pose` and `<name>/odom` (with body rates) at 100 Hz.
- `emergency` stops the motors.
- `server.yaml`: the simulator uses the firmware PID controller instead of Mellinger
  (Mellinger has no rate mode).

| File | Purpose |
| --- | --- |
| `crazyflie_server.py`, `crazyflie_sil.py` | Patched simulator files |
| `testbed_angle.yaml`, `testbed_rate.yaml` | crazyflies.yaml + PID controller + angle/rate mode + 100 Hz odom. `testbed_rate.yaml` also has 10 Hz status and the body-rate topic for Chris's framework on the real drone. |
| `install.sh` | Installs the patch (originals backed up as `.orig`) and copies configs + demo to `~/testbed`. `--undo` restores. |

```bash
bash sim_patch/install.sh
bash sim_patch/install.sh --undo
```

Modified from [Crazyswarm2](https://github.com/IMRCLab/crazyswarm2), MIT License
(see `LICENSE-crazyswarm2`).
