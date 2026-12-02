"""Chris's OuterLoopPID -> Crazyswarm2 adapter conversions -> patched Crazyswarm2 sim (no ROS)."""
import math, sys, types
# Offline check without ROS: Chris's OuterLoopPID -> conversions -> patched crazyflie_sim.
# usage: python3 test_offline_chris_pid_on_sim.py <framework_root> hover|step|circle
#   <framework_root>    folder that contains velocity_control_framework/ (with these backend files copied in)
#   CF_FIRMWARE_BUILD   folder with the built cffirmware Python bindings
#   CF_SIM_PATH         folder that contains the patched crazyflie_sim package
import os
FRAMEWORK = sys.argv[1]
sys.path[:0] = [os.environ['CF_FIRMWARE_BUILD'], os.environ['CF_SIM_PATH'], FRAMEWORK]
for n in ['rclpy', 'rclpy.node', 'rclpy.time', 'rosgraph_msgs', 'rosgraph_msgs.msg']:
    sys.modules[n] = types.ModuleType(n)
sys.modules['rclpy.node'].Node = object; sys.modules['rclpy.time'].Time = object
sys.modules['rosgraph_msgs.msg'].Clock = object
import numpy as np, rowan
from crazyflie_sim.backend.np import Quadrotor
from crazyflie_sim.crazyflie_sil import CrazyflieSIL
from crazyflie_sim.sim_data_types import State
from velocity_control_framework.backends.crazyswarm2_conversions import (
    command_to_twist_values, quaternion_to_framework_attitude, body_rates_from_omega)
from velocity_control_framework.controllers.outer_loop_pid import (
    OuterLoopPIDController, OuterLoopPIDConfig)
from velocity_control_framework.interfaces import DroneState, Reference
from dataclasses import replace

scen = sys.argv[2]
DT = 0.0005; t = 0.0
uav = Quadrotor(State(pos=np.array([0.0, 0.0, 0.0])))
cf = CrazyflieSIL('cf231', [0.0, 0.0, 0.0], 'pid', lambda: t)
def step():
    global t
    cf.getSetpoint(); a = cf.executeController(); uav.step(a, DT); t += DT; cf.setState(uav.state)

cf.takeoff(0.5, 2.0)
while t < 4.0: step()

# Chris's hardware gains, only the thrust band moved to the simulator's hover point
# (sim hovers at raw ~49,100 -> normalized (49100-10001)/49999 = 0.782).
base = OuterLoopPIDConfig.stage5_hardware_candidate()
eq = (49100 - 10001) / 49999
cfg = replace(base, equilibrium_thrust=eq, min_thrust=eq - 0.045,
              max_thrust=min(1.0, eq + 0.045))
ctrl = OuterLoopPIDController(cfg)

def framework_state():
    s = uav.state
    roll, pitch, yaw = quaternion_to_framework_attitude(*s.quat)
    p, q, r = body_rates_from_omega(*s.omega)
    return DroneState(position=s.pos.copy(), velocity=s.vel.copy(), roll=roll, pitch=pitch,
                      yaw=yaw, timestamp=t, p=p, q=q, r=r)

def ref_at(tau):
    if scen == 'hover':
        return np.array([0, 0, 0.5]), np.zeros(3)
    if scen == 'step':
        return (np.array([0.3, 0.0, 0.6]) if 3 <= tau < 9 else np.array([0, 0, 0.5])), np.zeros(3)
    w = 2 * math.pi / 10; r = 0.3 * min(1, tau / 2)
    return (np.array([r * math.cos(w*tau) - r, r * math.sin(w*tau), 0.5]),
            np.array([-r*w*math.sin(w*tau), r*w*math.cos(w*tau), 0]))

def send_twist(lin_x, lin_y, lin_z, ang_z):
    # exactly what the patched sim server does with cmd_vel_legacy (rate mode)
    cf.cmdVelLegacy(lin_y, -lin_x, ang_z, min(max(lin_z, 0), 60000), True, True)

send_twist(0, 0, 0, 0)  # thrust unlock packet, as the adapter does
err, maxtilt, t0 = [], 0.0, t
while t - t0 < 14.0:
    tau = t - t0
    pos, vel = ref_at(tau)
    st = framework_state()
    ref = Reference(position=pos, velocity=vel)
    cmd = ctrl.update(st, ref, 0.01)
    send_twist(*command_to_twist_values(cmd.roll_rate, cmd.pitch_rate, cmd.yaw_rate, cmd.thrust, 'sim'))
    for _ in range(20): step()
    e = np.linalg.norm(uav.state.pos - pos); err.append(e)
    maxtilt = max(maxtilt, abs(math.degrees(st.roll)), abs(math.degrees(st.pitch)))
    if abs(tau-8.0)<0.006: print(f"  tau=8s pos={uav.state.pos.round(3)} ref={pos.round(3)}")
    if e > 1.5 or uav.state.pos[2] < 0.05:
        print(f'{scen}: FAILED at tau={tau:.2f}s pos={uav.state.pos.round(3)}'); sys.exit(1)
e = np.array(err[100:])
print(f'{scen}: rms err {np.sqrt((e**2).mean()):.3f} m, max {e.max():.3f} m, max tilt {maxtilt:.1f} deg, '
      f'final pos {uav.state.pos.round(3)}')
