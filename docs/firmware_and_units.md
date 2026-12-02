# Firmware stages, command format and units

Checked against the code in this repository, Crazyswarm2 1.0.7, crazyflie_cpp,
cflib 0.1.32 and crazyflie-firmware (2025.02 tag for the simulator bindings).

## 1. Which firmware control stages are used

Firmware PID controller (`stabilizer.controller = 1`, `controller_pid.c`).

| Stage | Takeoff / landing (built-in) | Student control, angle mode | Student control, rate mode |
| --- | --- | --- | --- |
| Position PID (position → attitude, thrust) | Firmware | Off (`mode.x/y/z = modeDisable`) | Off |
| Attitude PID (angle → rate) | Firmware | **Firmware** (student sends angles) | Off (`mode.roll/pitch = modeVelocity`) |
| Rate PID (rate → torque) | Firmware | Firmware | **Firmware** (student sends rates) |
| Yaw | Firmware | Rate (student sends yaw rate) | Rate |
| Power distribution (thrust + torques → 4 motors) | Firmware | Firmware | Firmware |

So in rate mode the student does position and attitude control, and the firmware
only closes the body-rate loop and mixes the motors. This matches Chris's framework
("the firmware retains the inner body-rate PID and motor mixer").

The mode is set by `flightmode.stabModeRoll` / `stabModePitch` (1 = angle, 0 = rate)
in the Crazyswarm2 config, not per message.

## 2. Command sent by the controller

ROS topic `/<cf>/cmd_vel_legacy`, type `geometry_msgs/Twist`, 100 Hz:

| Field | Rate mode meaning | Unit |
| --- | --- | --- |
| `linear.y` | roll rate | deg/s |
| `linear.x` | pitch rate (cpp backend and sim; sign flips on the cflib backend) | deg/s |
| `angular.z` | yaw rate (firmware applies `attitudeRate.yaw = -value`) | deg/s |
| `linear.z` | total thrust | raw 0–60,000 (uint16); below 1,000 = 0 |

Chris's framework uses rad/s and normalized thrust 0–1; `framework_backend/crazyswarm2_conversions.py`
converts (thrust raw = 10,001 + 49,999 × thrust, same as cflib `send_setpoint_manual`) and fixes
the signs so the firmware gets the same setpoint as Chris's cflib adapter.

The firmware also has a newer "manual" setpoint with a per-message rate flag
(cflib `send_setpoint_manual`, used by Chris's cflib code). Crazyswarm2 does not expose it.

## 3. State sent to the controller

ROS topic `/<cf>/odom` (`nav_msgs/Odometry`), 100 Hz: position (m), linear velocity in the
world frame (m/s), orientation (quaternion). Body rates: in the patched simulator in
`twist.angular` (rad/s, body frame); on the real drone only through an extra custom log
topic (`stateEstimateZ.rateRoll/ratePitch/rateYaw`, mrad/s).

Real drone: the values are the drone's onboard estimate (Kalman filter, Flow deck), not raw
sensors. Simulator: the exact state from the physics engine (no estimator, no sensor noise).

## 4. Motor output units

Simulator chain (`sim_patch/crazyflie_sil.py`, `mujoco_backend/mujoco.py`):

1. Firmware `powerDistribution` + `powerDistributionCap` → motor command **PWM, 0–65,535** per motor.
2. `pwm_to_rpm`: RPM = 0.3265 × PWM + 3375 (0 below PWM 10,000), fit from IMRCLab crazyflie-system-id.
3. Physics backend `rpm_to_force`: force (g) = 2.55e-8·RPM² − 4.92e-5·RPM − 0.152, then × 9.81/1000 → **newtons**.
4. Thrust and torques (arm 0.046 m × 0.707, torque/thrust ratio 0.006) are applied to the body.

These coefficients are for the Crazyflie 2.0/2.1 with brushed motors. The Crazyflie 2.1 Brushless
has different motors, which is one reason the hover thrust differs (simulator about 43,100–49,400
raw vs. real about 32,400).
