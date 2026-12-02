# MuJoCo physics for Crazyswarm2's simulator

`mujoco.py` replaces only the physics of crazyflie_sim. The firmware code
(PID controller, motor mixing) and everything else stay the same:
patched odom + cmd_vel_legacy, the demo script, Chris's framework.

Uses the MuJoCo Menagerie Crazyflie model (`bitcraze_crazyflie_2/scene.xml`,
mass 0.027 kg), the same motor model as Crazyswarm2's np backend, and MuJoCo's
contacts and floor.

## Install (Ubuntu / WSL)
```bash
pip3 install mujoco
cd ~ && git clone --depth 1 --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie
(cd ~/mujoco_menagerie && git sparse-checkout set bitcraze_crazyflie_2)
cd <this repository>
sudo cp mujoco_backend/mujoco.py /opt/ros/humble/local/lib/python3.10/dist-packages/crazyflie_sim/backend/mujoco.py
sudo sed -i 's/backend: np/backend: mujoco/' /opt/ros/humble/share/crazyflie/config/server.yaml
```
Undo: `sudo sed -i 's/backend: mujoco/backend: np/' /opt/ros/humble/share/crazyflie/config/server.yaml`

## Run
```bash
export CF_MUJOCO_SCENE=$HOME/mujoco_menagerie/bitcraze_crazyflie_2/scene.xml
export CF_MUJOCO_VIEWER=1        # MuJoCo 3D window
ros2 launch crazyflie launch.py backend:=sim mocap:=False rviz:=True teleop:=False crazyflies_yaml_file:=$HOME/testbed/testbed_rate.yaml
```
Optional: `export CF_MUJOCO_MASS=0.040` to try a heavier drone.

Hover thrust changes with the physics: np about 49,400 raw, MuJoCo (0.027 kg) about 43,100 raw,
real cf21bl about 32,400 raw. With the demo: `--hover-thrust 43100`.

## Tested offline (no ROS)
Firmware built-in takeoff from the MuJoCo floor works. Chris's OuterLoopPID through the
Crazyswarm2 adapter conversions, rate mode, equilibrium thrust 0.663:
| Scenario | RMS error | Max error |
| --- | --- | --- |
| hover 0.5 m | 0.022 m | 0.037 m |
| step | 0.165 m | 0.348 m (reached 0.319, 0.626 vs. 0.3, 0.6) |
| circle | 0.234 m | 0.276 m |

Not tested yet: under ROS on the real machine, and the viewer window.
Limits: one drone only; motor model is still the CF2.0 one from the np backend.
