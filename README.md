# ARM6: 6-DOF Pick-and-Place with ROS 2, Gazebo and MoveIt 2

A 6-DOF arm with a two-finger gripper picks a cube from one stand and places it on another, carrying it in a **straight line**. The project goes all the way from the math (DH model, closed-form IK, Jacobian, dynamics, trajectory planning) to a ROS 2 simulation. The task is solved twice:

- **Version A:** the arm is driven by **my own IK and trajectory code**, in Python with no MoveIt.
- **Version B:** the same task is planned with **MoveIt 2**, in C++ with OMPL and Pilz planners.

**Stack:** ROS 2 Lyrical / Jazzy · Gazebo Jetty / Harmonic · ros2_control · MoveIt 2 · Python · C++ · MATLAB

> **Status: in progress (learning project).** The math and both simulation versions work, as described under Results. Next steps are a GUI demo video, hardware, and perception-based picking.

<p align="center">
  <img src="docs/images/arm6_render.png" width="60%" alt="ARM6 carrying the cube">
  <br><sub>ARM6 carrying the cube along its straight-line path, rendered from the URDF. Blue: pick stand. Green: place stand.</sub>
</p>

## Results

**Both versions complete the task in Gazebo.** The cube starts on the pick stand at y = −15 cm and ends on the place stand at y = +14.2 cm. It is upright at the right height, about 8 mm short of centre because it slips slightly in the gripper.

<p align="center">
  <img src="docs/images/gazebo_pick_place.png" width="85%" alt="Gazebo run of Version A">
</p>

These are the measured joint angles from `/joint_states` and the cube position from Gazebo during a Version A run. Joint 1 and joint 6 move together because the gripper keeps its yaw fixed. The raw data is in [`docs/sim_results/`](docs/sim_results).

| Check | ROS 2 Lyrical + Gazebo Jetty | ROS 2 Jazzy + Gazebo Harmonic |
|---|---|---|
| `colcon build` of all 5 packages, including C++ | ✅ | ✅ |
| Gazebo + ros2_control: all 3 controllers active | ✅ | ✅ |
| Version A, own IK: cube placed | ✅ y = +14.4 cm | ✅ y = +14.2 cm |
| Version B, MoveIt 2: every line 100% solved, cube placed | ✅ | ✅ |

| Check | Result |
|---|---|
| Python math vs Pinocchio, 200 random poses | ✅ FK, IK, Jacobian and mass matrix agree to about 1e-13 or better; gravity and torques to about 1e-9 |
| Unit tests (`arm6_pick_place/test`) | ✅ 4/4 pass |
| MATLAB functions vs Python | ✅ identical FK, IK and Jacobian |

The simulation runs were done headless (Gazebo server only, no GUI). The recorded plot is from the Jazzy run. Not yet run: the RViz and Gazebo GUIs, and the MATLAB Robotics System Toolbox sections.

**Issues found and fixed during validation:**

1. **Trajectory goal rejected (both distributions).** The `joint_trajectory_controller` rejects a goal whose final point is not exactly at rest. The straight-line segments ended with about 3×10⁻⁵ rad/s of leftover velocity from the Jacobian, so the "down to cube" goal was rejected. The final point's velocity is now forced to zero in `pick_place_own_ik.py`.
2. **Lyrical: `ament_target_dependencies()` removed.** The C++ package now links with modern CMake targets (`target_link_libraries`), which build on both distributions.
3. **Lyrical: controller settings not loaded.** Controllers no longer read their settings from the shared config file automatically. The spawners now pass `--param-file controllers.yaml`, which Jazzy accepts as well.

## The robot

| | |
|---|---|
| Kinematics | 6 revolute joints, d1 = 0.20 m, a2 = 0.25 m, d4 = 0.22 m, d6 = 0.13 m |
| Wrist | Spherical (axes 4, 5 and 6 meet at one point), so the IK has a closed-form solution |
| Gripper | 2 prismatic fingers, 0–7 cm opening |
| Moving mass | 3.6 kg |
| Task | 4 cm, 50 g cube from (0.30, −0.15) to (0.30, +0.15) m, on 10 cm stands |

<p align="center">
  <img src="math/python/figures/02_ik_solutions.png" width="45%" alt="IK solutions">
  <img src="math/python/figures/05_trajectory.png" width="45%" alt="Trajectory">
</p>

## What's inside

| Part | Content | Where |
|---|---|---|
| Math (Python) | DH, FK, closed-form IK (8 solutions), Jacobian and singularities, mass matrix, Coriolis and gravity, quintic and straight-line trajectories, motor torques | `math/python` |
| Math (MATLAB) | The same functions, plus Robotics System Toolbox checks and an optional ROS Toolbox link | `math/matlab` |
| Derivations | Every equation written out | `docs/derivations.md` |
| Robot description | URDF/xacro with inertias and ros2_control tags (Gazebo or mock hardware) | `ros2_ws/src/arm6_description` |
| Simulation | Gazebo world, gz_ros2_control, trajectory controllers | `ros2_ws/src/arm6_gazebo` |
| Version A | Pick and place using my own IK and trajectory code | `ros2_ws/src/arm6_pick_place` |
| MoveIt config | SRDF, OMPL and Pilz pipelines, controllers | `ros2_ws/src/arm6_moveit_config` |
| Version B | Pick and place planned by MoveIt (C++ MoveGroupInterface) | `ros2_ws/src/arm6_moveit_demo` |

## Quick start

```bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash

ros2 launch arm6_gazebo sim.launch.py                          # terminal 1
ros2 launch arm6_pick_place pick_place_own_ik.launch.py        # terminal 2: Version A
```

For Version B, RViz, the math scripts and troubleshooting, see **[docs/GUIDE.md](docs/GUIDE.md)**.

## Next steps

- [ ] Record a GUI demo (Gazebo and RViz) for this README
- [ ] Detect the cube with a camera instead of using a fixed position
- [ ] Use a grasp plugin so the cube no longer slips in the gripper
- [ ] Run the arm on real hardware with servo or stepper drivers

## Author

**Ermias Nursefa**, Electromechanical Engineer (AASTU), MSc AI student. GitHub: [ermanur1](https://github.com/ermanur1)
