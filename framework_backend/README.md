# Crazyswarm2 backend for velocity_control_framework

Lets the framework (Control, Reference, Runner, Logging) fly through Crazyswarm2:
the patched Crazyswarm2 simulator, the real drone (cpp or cflib backend), or CrazySim
(cflib backend). The framework code does not change; only the backend objects do.

## Files (copy into `velocity_control_framework/backends/`)
| File | What it does |
| --- | --- |
| `crazyswarm2_connection.py` | One ROS 2 node in a background thread + Crazyswarm2 services (arm, takeoff, land, hand_back, emergency) |
| `crazyswarm2_state_provider.py` | `StateProvider`: reads `<cf>/odom` (+ `<cf>/rates` on the real drone) and returns `DroneState` |
| `crazyswarm2_command_adapter.py` | `CommandAdapter`: sends `BodyRateThrustCommand` on `<cf>/cmd_vel_legacy` |
| `crazyswarm2_conversions.py` | Pure unit/sign conversions (no ROS), documented and testable |
| `test_offline_chris_pid_on_sim.py` | Offline closed-loop test without ROS: OuterLoopPID -> conversions -> patched simulator |
| `run_chris_pid_crazyswarm2.py` | Flies Chris's PID over ROS: built-in takeoff → his controller → landing |
| `run_flight_crazyswarm2.py` | Chris's full production flight (`experiments/run_flight.py`) with a `--backend sim/cpp/cflib` switch |
| `test_offline_production_flight.py` | Offline test without ROS: that production flight in the patched simulator, real time |

## Chris's full production flight through Crazyswarm2 (recommended)

`run_flight_crazyswarm2.py` runs `experiments/run_flight.py` unchanged in substance:
same controller and hardware gains, references (fixed hover, circle), takeoff from the
ground by Chris's controller, safety envelope, supervisor checks, landing check and
FlightLogger. Only the backend changes.

```bash
cp framework_backend/crazyswarm2_*.py ~/drone-control-framework/velocity_control_framework/backends/
cp framework_backend/run_flight_crazyswarm2.py ~/drone-control-framework/experiments/
cd ~/drone-control-framework
deactivate 2>/dev/null                      # ROS's Python, not the .venv

# window 1: Crazyswarm2 server with testbed_rate.yaml (sim or cpp)
# simulator (MuJoCo physics):
python3 -m experiments.run_flight_crazyswarm2 --backend sim --reference circular --equilibrium-thrust 0.663 --execute
# real drone (hardware-tuned thrust, no override):
python3 -m experiments.run_flight_crazyswarm2 --backend cpp --reference fixed-hover --execute
```
Without `--execute` it only prints the setup. Logs go to `log/` like Chris's runner.

Real drone notes:
- `testbed_rate.yaml` already has what the real drone needs: rate mode, `status` at 10 Hz
  (arming confirmation, supervisor checks) and the `rates` topic (body rates p, q, r).
- Arming uses Crazyswarm2's `arm` service and waits for the firmware to report
  `is_armed` and `can_fly`, like Chris's cflib runner.
- A safety violation calls emergency stop (motors off), the same as Chris's runner.

## Simple script (built-in takeoff, then Chris's controller)
```bash
cp framework_backend/crazyswarm2_*.py ~/drone-control-framework/velocity_control_framework/backends/
cp framework_backend/run_chris_pid_crazyswarm2.py ~/drone-control-framework/
cd ~/drone-control-framework
python3 run_chris_pid_crazyswarm2.py --backend sim --scenario circle --eq-thrust 0.663   # MuJoCo sim
```
Use ROS's Python (not the .venv). `--eq-thrust`: 0.788 default sim, 0.663 MuJoCo, about 0.45 real drone.

## Usage
```python
from velocity_control_framework.backends.crazyswarm2_connection import Crazyswarm2Connection
from velocity_control_framework.backends.crazyswarm2_state_provider import Crazyswarm2StateProvider
from velocity_control_framework.backends.crazyswarm2_command_adapter import Crazyswarm2CommandAdapter

conn = Crazyswarm2Connection('cf231', backend='sim')   # 'sim', 'cpp' (real drone) or 'cflib' (incl. CrazySim)
runner = UniversalRunner(
    state_provider=Crazyswarm2StateProvider(conn),
    command_adapter=Crazyswarm2CommandAdapter(conn),
    flight_program=...,                     # unchanged
    arm=lambda: conn.arm(True),
    disarm=lambda: conn.arm(False),
    emergency_stop=conn.emergency,
)
runner.run()
```

## Required Crazyswarm2 config (crazyflies.yaml)
```yaml
firmware_params:
  flightmode:
    stabModeRoll: 0      # body-rate mode
    stabModePitch: 0
  stabilizer:
    controller: 1        # PID
firmware_logging:
  enabled: true
  default_topics:
    odom:
      frequency: 100
  custom_topics:         # real drone only: body rates p, q, r (odom has none)
    rates:
      frequency: 100
      vars: ["stateEstimateZ.rateRoll", "stateEstimateZ.ratePitch", "stateEstimateZ.rateYaw"]
```

## Conventions (same as the cflib backends)
The firmware receives exactly the same setpoint as with `CrazyflieCommandAdapter`
(`send_setpoint_manual`, rate=True), and `DroneState` uses the same signs as
`CrazyflieStateProvider` (legacy pitch sign from `stateEstimate.pitch`, `q` from
`stateEstimateZ.ratePitch`). Derivation is in `crazyswarm2_conversions.py`.

Note: Crazyswarm2's cpp and cflib backends flip the pitch sign of `cmd_vel_legacy`
differently (cflib's `send_setpoint` negates pitch, crazyflie_cpp does not). The adapter
handles this through the `backend` argument, so pick the one the server runs with.

## Tested
Offline (no ROS): Chris's `stage5_hardware_candidate` gains, thrust band moved to the
simulator's hover point, through the conversions into the patched simulator in rate mode.
| Scenario | RMS error | Max error |
| --- | --- | --- |
| hover 0.5 m | 0.007 m | 0.039 m |
| step +0.3 m x, +0.1 m z | 0.164 m | 0.342 m (reached 0.321, 0.607 vs. 0.3, 0.6) |
| circle r = 0.3 m, 10 s lap | 0.238 m | 0.275 m (lags with these gentle gains) |
With the pitch sign flipped on purpose, the step diverges after 1.5 s, so the sign mapping is checked.

Over ROS (Nov 23): circle in the MuJoCo simulator, takeoff to landing.

Offline (Dec 2): Chris's full production flight through the same conversions, MuJoCo physics:
| Reference | Result |
| --- | --- |
| fixed-hover | His takeoff from the ground, hover at 0.36 m, landing; landing check SUCCESS |
| circular | Circle r = 0.15 m, tracking RMS 0.088 m (max 0.124 m); landing check SUCCESS |

Not tested yet: `run_flight_crazyswarm2.py` over ROS, and anything on the real drone.

## Open points
- Hover thrust differs: simulator about 49,100 raw (0.782 normalized), real cf21bl about
  32,400 raw (0.449). The thrust band in the config must be set per backend until the
  simulator parameters are matched (e.g. MuJoCo physics).
- The adapter sends one zero-thrust packet before the first command (firmware thrust lock).
  If the framework hands over mid-air, that is a 10 ms thrust dip.
- Takeoff: in the test, Crazyswarm2's built-in takeoff is used first, then the controller
  takes over. Taking off from the ground with rate commands is not tested in the simulator.
