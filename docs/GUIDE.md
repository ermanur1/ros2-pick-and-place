# ARM6 step-by-step guide

A complete learning project. One small 6-DOF arm with a 2-finger gripper picks a cube from one stand and places it on another, moving in a **straight line**. Everything is derived and checked:

| Part | What you learn | Where |
|---|---|---|
| Robot model | URDF/xacro, links, joints, inertia, ros2_control | `ros2_ws/src/arm6_description` |
| Math (Python) | DH, forward kinematics, closed-form IK, Jacobian & singularities, mass matrix & dynamics, quintic + straight-line trajectories | `math/python` |
| Math (MATLAB) | the same, checked against the Robotics System Toolbox; optional ROS Toolbox link | `math/matlab` |
| Written derivations | every equation, explained | `docs/derivations.md` |
| Gazebo | world, physics, gz_ros2_control, controllers | `ros2_ws/src/arm6_gazebo` |
| Version A | the robot driven by **our own** IK + trajectory code | `ros2_ws/src/arm6_pick_place` |
| MoveIt 2 | SRDF, planners (OMPL, Pilz), controllers, RViz | `ros2_ws/src/arm6_moveit_config` |
| Version B | the same task planned by **MoveIt** (C++) | `ros2_ws/src/arm6_moveit_demo` |

Tested on **Ubuntu 26.04 + ROS 2 Lyrical + Gazebo Jetty** and on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**.

```
ros2-pick-and-place/
├── README.md                    overview and results
├── docs/GUIDE.md                this step-by-step guide
├── arm6.urdf                    plain URDF (for MATLAB / Pinocchio)
├── docs/derivations.md          the math, written out
├── math/
│   ├── python/                  arm_model.py + 00..05 scripts + figures/
│   └── matlab/                  arm6_*.m functions + main_arm6.m
└── ros2_ws/src/
    ├── arm6_description/        URDF/xacro, RViz display
    ├── arm6_gazebo/             world, controllers.yaml, sim launch
    ├── arm6_pick_place/         Version A (Python, our IK)
    ├── arm6_moveit_config/      MoveIt config
    └── arm6_moveit_demo/        Version B (C++, MoveIt)
```

---

## The robot

| | |
|---|---|
| Lengths | $d_1$ = 0.20 m, $a_2$ = 0.25 m, $d_4$ = 0.22 m, $d_6$ = 0.13 m |
| Wrist | spherical (axes 4, 5, 6 meet in one point) → closed-form IK |
| Gripper | 2 sliding fingers, 0–7 cm opening |
| Moving mass | 3.6 kg |
| Task | 4 cm cube, from (0.30, −0.15) to (0.30, +0.15), both on 10 cm stands |

---

## Suggested learning order

1. `python3 01_forward_kinematics.py`: see the DH matrices and the arm in 3 poses
2. `python3 02_inverse_kinematics.py`: one pose, 8 answers
3. `python3 03_jacobian.py`: singularities from det(J)
4. `python3 04_dynamics.py`: mass matrix, gravity, Coriolis
5. `python3 05_trajectory.py`: the full pick-and-place plan + motor torques
6. MATLAB `main_arm6.m`, section by section
7. RViz → Gazebo → Version A → MoveIt demo → Version B

Read the matching section of `docs/derivations.md` next to each step.

---

## 1. Math in Python

Needs `numpy`, `sympy` and `matplotlib` (the `python3-numpy python3-sympy python3-matplotlib` apt packages).

```
cd math/python
python3 01_forward_kinematics.py
```

Figures go to `math/python/figures/`, and `05` also writes `trajectory.csv`.

Optional independent check (prints `OK` for FK, IK, Jacobian, mass matrix, gravity, torques):

```
pip install pin --break-system-packages
python3 00_verify_with_pinocchio.py ../../arm6.urdf
```

## 2. Math in MATLAB

Needs the Robotics System Toolbox (ROS Toolbox only for the optional section 8). Open `math/matlab/main_arm6.m` and run it section by section (Ctrl+Enter). It loads `arm6.urdf` from the repo root.

---

## 3. ROS 2 workspace

Copy the five packages into your workspace (or use `ros2_ws` directly), then build. One command per line:

```
cd ~/ros2-pick-and-place/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Run `source install/setup.bash` in **every new terminal**.

### 3a. Look at the robot (RViz + sliders)
```
ros2 launch arm6_description display.launch.py
```

### 3b. Gazebo simulation
```
ros2 launch arm6_gazebo sim.launch.py
```
You should see the arm, a blue stand with a red cube and a green stand. Check the controllers:
```
ros2 control list_controllers
```
All three should be `active`: `joint_state_broadcaster`, `arm_controller` and `gripper_controller`.

### 3c. Version A: pick and place with OUR math (2nd terminal)
```
ros2 launch arm6_pick_place pick_place_own_ik.launch.py
```

### 3d. MoveIt on its own (fake robot, no Gazebo)
```
ros2 launch arm6_moveit_config demo.launch.py
```
Drag the orange marker, then click **Plan & Execute**.

### 3e. Version B: pick and place with MoveIt (Gazebo running)
Restart `sim.launch.py` first so the cube is back on the pick stand. Then:
```
ros2 launch arm6_moveit_config moveit_sim.launch.py
```
```
ros2 launch arm6_moveit_demo pick_place_moveit.launch.py
```

---

## Troubleshooting

| Problem | Fix |
|---|---|
| Gazebo window is black or crashes in VirtualBox | `export LIBGL_ALWAYS_SOFTWARE=1` before launching; give the VM ≥ 8 GB RAM and enable 3D acceleration |
| Controllers stay `inactive` / spawner timeout | Gazebo is slow to start: wait, or relaunch. Check `ros2 control list_hardware_interfaces` |
| Cube slips out of the fingers | Raise `effort` of the finger joints in the xacro (20 → 40) or `mu1/mu2` (2.0 → 3.0); close further (`GRIPPER_CLOSED` 0.012 → 0.008) |
| MoveIt "cartesian path: 60 % solved" | Normal sometimes with KDL IK. Run again, or start from `home` |
| `xacro: command not found` | `sudo apt install ros-$ROS_DISTRO-xacro` |
| A package isn't found after building | You forgot `source install/setup.bash` in this terminal |

---

## How it was checked

* **Python math vs Pinocchio** (an independent library reading the URDF), 200 random poses: FK, IK, Jacobian and mass matrix agree to ~1e-15, gravity and torques to ~1e-9.
* **MATLAB functions vs Python**: FK, IK and Jacobian identical (tested in Octave).
* **Trajectory**: all IK solutions within joint limits, straight lines straight to < 0.0001 mm, speeds below the URDF limits (unit tests in `arm6_pick_place/test`).
* **URDF/xacro** processes in all modes. SRDF collision pairs were found by sampling 20,000 random poses.
* **Build and simulation**: all 5 packages build with `colcon` on ROS 2 Lyrical and Jazzy. Version A and Version B were both run headless in Gazebo Jetty and Harmonic and moved the cube to the place stand (see the main README).
* **Not yet run**: the RViz/Gazebo GUIs, `demo.launch.py` (MoveIt with mock hardware), and the MATLAB toolbox sections of `main_arm6.m`.

> `arm6_pick_place/arm6_pick_place/arm_model.py` is a copy of `math/python/arm_model.py`. If you change the math, copy it again.
