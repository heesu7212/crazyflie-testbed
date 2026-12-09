# Real drone notes (Crazyflie 2.1 Brushless, cf231)

## Setup that works

- Firmware 2026.08 / 2026.10, Flow deck v2, Crazyradio 2.0 (firmware 5.5).
- WSL2: attach the Crazyradio with `usbipd attach --wsl --busid <BUSID>` (PowerShell).
- Crazyswarm2 cpp backend:
  ```bash
  ros2 launch crazyflie launch.py backend:=cpp mocap:=False rviz:=True teleop:=False \
       crazyflies_yaml_file:=$HOME/testbed/testbed_angle.yaml
  ```
  Wait for `Logging to /odom at 100 Hz`.
- Demo with the onboard position controller tracking our reference:
  ```bash
  python3 ~/testbed/testbed_demo.py --real --onboard --mode angle --scenario circle \
          --height 0.4 --duration 12 --max-dist 0.8
  ```
- Emergency stop: `ros2 service call /cf231/emergency std_srvs/srv/Empty`.
  After any emergency, tumble or safety landing: power-cycle the drone and restart the server.

## Chris's controller on the real drone (first flight checklist)

1. Charged battery (> 3.8 V at rest), drone flat, cable clear of the propellers.
2. Window 1: `ros2 launch crazyflie launch.py backend:=cpp mocap:=False rviz:=True teleop:=False crazyflies_yaml_file:=$HOME/testbed/testbed_rate.yaml`
3. Check: `ros2 topic hz /cf231/odom` (~100), `ros2 topic hz /cf231/rates` (~100), `ros2 topic echo /cf231/status --once` (supervisor_info includes 1 = can be armed).
4. Dry run: `python3 -m experiments.run_flight_crazyswarm2 --backend cpp --reference fixed-hover` (prints only).
5. Fly: add `--execute`. Keep the emergency command ready.

## Hardware fixes found

- Propellers: `55-35R` = CW, `55-35` = CCW; same type on the diagonals; ring side up.
  Wrong diagonals gave no lift.
- Motor M3 spun backward: fixed with esc-configurator.com (ESC 3 Motor Direction → Reversed).
- `SUP: M3 arming RPM check [FAIL]`: the battery cable touched the M3 propeller.
- Brushless drones auto-disarm if takeoff does not follow arming quickly; the scripts arm
  and take off back to back.

## Measured values

- Hover thrust: about 32,400 raw (normalized 0.449), battery about 3.65 V under load.
- Radio latency: mostly 10–20 ms, spikes up to 160 ms through WSL usbipd.

## Open issue

With our own controller on `cmd_vel_legacy` (angle mode, hover), the drone tilts past 30°
about 0.4 s after hand-over and the safety check lands it. The same reference flown by the
onboard controller (`--onboard`) works. Suspects: thrust units or magnitude at hand-over
(sim hover 49,100 vs. real 32,400), command sign on hardware, latency spikes.
`demo/bag_check.py <bag>` prints state and commands around the hand-over.

For Chris's framework on the real drone, the state provider needs body rates:
add the `rates` custom topic from `framework_backend/README.md` to the config.
