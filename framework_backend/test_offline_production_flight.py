"""Chris's full production flight (ProductionFlightProgram + UniversalRunner + FlightLogger)
with providers that mimic the Crazyswarm2 ones: same conversions, patched SIL, MuJoCo physics.
Runs in real time (wall clock), like the real runner. No ROS needed.

usage (from the drone-control-framework root, with this repo's backend files and
run_flight_crazyswarm2.py copied in):
    CF_FIRMWARE_BUILD=<cffirmware build dir> CF_SIM_PATH=<dir with patched crazyflie_sim incl. backend/mujoco.py> \
    CF_MUJOCO_SCENE=~/mujoco_menagerie/bitcraze_crazyflie_2/scene.xml \
    python3 test_offline_production_flight.py . fixed-hover|circular mujoco|np
"""
import os, sys, time, types
FRAMEWORK, ref, physics = sys.argv[1], sys.argv[2], sys.argv[3]
sys.path[:0] = [os.environ['CF_FIRMWARE_BUILD'], os.environ['CF_SIM_PATH'], FRAMEWORK]
for n in ['rclpy', 'rclpy.node', 'rclpy.time', 'rosgraph_msgs', 'rosgraph_msgs.msg']:
    sys.modules[n] = types.ModuleType(n)
class _Pub:
    def publish(self, m): pass
class _Node:
    def create_publisher(self, *a): return _Pub()
class _Time:
    def __init__(self, seconds=0): pass
    def to_msg(self): return None
class _Clock: clock = None
sys.modules['rclpy.node'].Node = _Node; sys.modules['rclpy.time'].Time = _Time
sys.modules['rosgraph_msgs.msg'].Clock = _Clock
import numpy as np
from crazyflie_sim.crazyflie_sil import CrazyflieSIL
from crazyflie_sim.sim_data_types import State
if physics == 'mujoco':
    from crazyflie_sim.backend.mujoco import Backend
else:
    from crazyflie_sim.backend.np import Backend
from velocity_control_framework.backends.crazyswarm2_conversions import (
    command_to_twist_values, quaternion_to_framework_attitude, body_rates_from_omega)
from velocity_control_framework.interfaces import DroneState
from velocity_control_framework.logger import FlightLogger
from velocity_control_framework.runner import UniversalRunner, UniversalRunnerConfig
from experiments.run_flight import _log_step
from experiments.run_flight_crazyswarm2 import build_program, run_configuration

eq = {'mujoco': 0.663, 'np': 0.788}[physics]
init = State(pos=np.array([0.0, 0.0, 0.0]))
be = Backend(_Node(), ['cf231'], [init])
cf = CrazyflieSIL('cf231', [0.0, 0.0, 0.0], 'pid', be.time)
sim = {'state': init, 'wall': None, 'maxz': 0.0, 'maxtilt': 0.0}

def advance():
    now = time.monotonic()
    if sim['wall'] is not None:
        n = int(min(now - sim['wall'], 0.1) / 0.0005)
        for _ in range(n):
            cf.getSetpoint(); a = cf.executeController(); sim['state'] = be.step([None], [a])[0]
            cf.setState(sim['state'])
    sim['wall'] = now
    sim['stamp'] = time.monotonic()  # like odom arrival time

class SimProvider:
    def start(self): pass
    def stop(self): pass
    def get_state(self):
        t = time.monotonic(); advance(); sim['stamp'] = t
        s = sim['state']
        r, p, y = quaternion_to_framework_attitude(*s.quat); pr, qr, rr = body_rates_from_omega(*s.omega)
        sim['maxz'] = max(sim['maxz'], float(s.pos[2]))
        sim['maxtilt'] = max(sim['maxtilt'], abs(np.degrees(r)), abs(np.degrees(p)))
        return DroneState(position=s.pos.copy(), velocity=s.vel.copy(), roll=r, pitch=p, yaw=y,
                          timestamp=sim['stamp'], p=pr, q=qr, r=rr)

class SimAdapter:  # same as Crazyswarm2CommandAdapter + patched server conversion (backend 'sim')
    def __init__(self): self.unlocked = False
    def _twist(self, lx, ly, lz, az): cf.cmdVelLegacy(ly, -lx, az, min(max(lz, 0), 60000), True, True)
    def send(self, c):
        advance()
        if not self.unlocked: self._twist(0, 0, 0, 0); self.unlocked = True
        self._twist(*command_to_twist_values(c.roll_rate, c.pitch_rate, c.yaw_rate, c.thrust, 'sim'))
    def stop(self):
        for _ in range(3): self._twist(0, 0, 0, 0)

class _Conn: backend = 'sim'; cf_name = 'cf231'
config, program = build_program(ref, 'sim', eq)
logger = FlightLogger(run_configuration(program, _Conn()), root=os.path.join(FRAMEWORK, 'log'))
quiet = lambda *a, **k: None
runner = UniversalRunner(state_provider=SimProvider(), command_adapter=SimAdapter(), flight_program=program,
                         arm=lambda: None, disarm=lambda: None, emergency_stop=lambda: None,
                         config=UniversalRunnerConfig(), log_callback=quiet, run_logger=logger)
t0 = time.monotonic()
runner.run()
print(f'[{physics}] {ref}: finished in {time.monotonic()-t0:.1f} s wall, landing confirmed = '
      f'{program.estimated_landing_confirmed}, max height {sim["maxz"]:.3f} m, max tilt {sim["maxtilt"]:.1f} deg, '
      f'final pos {np.round(sim["state"].pos, 3)}, log {logger.directory}')
