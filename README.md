# UR5e Vision-Guided Sorting Cell

**ROS 2 · MoveIt 2 · RViz 2 · MuJoCo · Gazebo Sim · OpenCV · C++ / Python**

A simulated industrial pick-and-place cell: a **UR5e** arm with a **Robotiq 2F-85** gripper
finds objects with an overhead camera, estimates their position and orientation,
and sorts them into bins, from a static table or straight off a **moving conveyor**.
The same application code runs on two physics engines (MuJoCo and Gazebo Sim),
selected with one launch argument.

![Demo: UR5e sorting cubes from a moving conveyor in MuJoCo](docs/media/demo.gif)

<sub>MuJoCo, conveyor mode, 4× speed: 12 cubes with random color and orientation, sorted 12/12. Left: MuJoCo, top right: RViz / MoveIt 2, bottom right: operator panel with the overhead camera view and the robot log.</sub>

## Results

| Metric | Value |
|---|---|
| Moving conveyor, 12 objects (2F-85 + vision yaw) | **12/12 correct, 106.4 s, 8.9 s per object** |
| Table clearing, MuJoCo + magnet gripper | 3 objects in 19.0 s, **6.3 s per object** |
| Table clearing, MuJoCo + Robotiq 2F-85 | 3 objects in 25.4 s, 8.5 s per object |
| Table clearing, Gazebo Sim (reliable config) | 3 objects in 32.0 s, 10.7 s per object, 0 failures in 4 runs |
| Cycle time optimization | 17 s → 7.5 s per object (up to 2.3× faster) |
| Object localization error (camera → world) | ~3 mm (Gazebo), ≤ 7 mm (MuJoCo) |
| Orientation (yaw) estimation error | ~0.01 rad |
| Rotated objects (45°, 34°, −40°) | 3/3 grasped on parallel faces |

## Features

- **Two simulators, one codebase.** `sim:=mujoco|gazebo`. MoveIt 2, the detector and the
  sorting logic are unchanged between backends.
- **Physical grasp with a Robotiq 2F-85** (MuJoCo): open → descend → close → verify
  the grasp from finger position → retry on miss, stop after 3 misses in a row.
  A magnet gripper is kept as a fallback mode (`gripper:=magnet`).
- **Vision-based grasp orientation.** The detector estimates each object's yaw
  (`cv2.minAreaRect`) and the wrist rotates before the grasp so the fingers land on
  parallel faces, not on edges.
- **Moving conveyor + feeder** (custom C++ MuJoCo plugin). A 12-object magazine drops cubes
  with random color and yaw onto a 0.15 m/s belt; the belt stops at the pick zone like a
  photo sensor would and restarts after the pick.
- **OpenCV perception:** HSV segmentation, contour filtering, pinhole back-projection to
  world coordinates, published as typed ROS 2 messages (`DetectedObjectArray`).
- **Industrial motion:** Cartesian approach/retreat (`compute_cartesian_path`), taught
  joint-space poses executed with the **Pilz PTP** planner, collision-aware planning scene.
- **Operator panel** (OpenCV): live camera view, detections, robot status and log;
  keyboard control (R / G / B / S / Q).
- **Autonomous mode:** clear the table or empty the line with one command.
- All tuning (heights, speeds, color → bin mapping) lives in YAML, not in code.

![Operator panel after a conveyor run](docs/media/conveyor_panel.png)

## Tech stack

| Area | Tools |
|---|---|
| Robotics framework | ROS 2, ros2_control, launch (Python), custom `.msg` interfaces |
| Motion planning | MoveIt 2 (MoveGroup action, Cartesian paths, Pilz PTP) |
| Visualization | RViz 2 (robot state, planned trajectories, planning scene), OpenCV operator panel |
| Simulation | MuJoCo (MJCF, MuJoCo Menagerie, mujoco_ros2_control), Gazebo Sim, ros_gz_bridge |
| Perception | OpenCV, cv_bridge |
| Languages | Python (rclpy), C++ (MuJoCo plugins) |
| Robot description | URDF / xacro, MJCF, SDF |
| Environment | Ubuntu on WSL2, Git / GitHub |

## Architecture

```
 overhead camera ──► cube_detector ──► /detections ──► pick_cube ──► MoveIt 2 (move_group)
 (MuJoCo / Gazebo)   HSV + pinhole +    (DetectedObject   grasp logic,      │
                     yaw (minAreaRect)   Array)           retries, bins     ▼
                                           │                         ros2_control
                                           ▼                  (joint_trajectory_controller)
                                     operator panel                        │
                                                                           ▼
                                                      UR5e + 2F-85 / magnet in the simulator
```

| Package / node | Role |
|---|---|
| `ur5e_sorter` | Main package: launch, detector, pick-and-place, operator panel, configs |
| `ur5e_sorter_interfaces` | Custom messages `DetectedObject`, `DetectedObjectArray` |
| `ur5e_mujoco` | MuJoCo backend: MJCF scene (UR5e and 2F-85 from MuJoCo Menagerie), `mujoco_ros2_control`, C++ magnet and conveyor plugins |
| `cube_detector` | Color segmentation, pixel → world, yaw; publishes `/detections` |
| `pick_cube` | Single MoveGroup action client: approach, grasp, verify, place |
| `add_table` | Adds the table to the MoveIt planning scene |
| `panel` | Operator UI |

## Quick start

Tested on Ubuntu in WSL2 (Windows 11), CPU-only rendering, ROS 2 with MoveIt 2.

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# MuJoCo, moving conveyor, Robotiq 2F-85
ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco conveyor:=true

# MuJoCo, table with 3 cubes
ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco

# MuJoCo with the magnet gripper
ros2 launch ur5e_sorter sorter_sim.launch.py sim:=mujoco gripper:=magnet

# Gazebo Sim
ros2 launch ur5e_sorter sorter_sim.launch.py
```

In the operator panel: **S** sorts everything, **R / G / B** pick one cube of that color, **Q** quits.

## Engineering notes

A few problems solved along the way:

- **Intermittent `CONTROL_FAILED` on 180° base rotations.** The controller log showed a
  shoulder_pan path error of 0.2026 rad against a 0.2 rad tolerance. Fixed by tuning PTP
  acceleration/velocity scaling (0.3 / 0.6) instead of adding waypoints: 0 failures in 4 runs.
- **MuJoCo tracking error 0.26 rad** after the port. Tuned servo gains down to 0.03–0.05 rad.
- **Wrist joint-limit violations** caused by yaw drift toward −2π. Fixed with a constrained flange yaw.
- **Gripper catching edges** of rotated cubes (fingers closed to 0.30 instead of 0.45).
  Fixed with vision-based wrist rotation.
- **Waiting arm hiding the object from the camera** on the conveyor. Moved the pick zone so the
  idle pose stays out of the camera's view.

## Roadmap

- [x] **1–2.** UR5e + MoveIt 2 in Gazebo Sim
- [x] **3.** Overhead camera, color detection, pixel → world (~3 mm)
- [x] **4.** One-command launch, collision-aware planning scene
- [x] **5.** Grasping, color sorting, operator panel
- [x] **6.** Cycle-time optimization, Pilz PTP, custom ROS 2 interfaces, YAML config
- [x] **6.5.** Second simulator: MuJoCo backend behind `sim:=mujoco`
- [ ] **7. Realistic cell** (in progress)
  - [x] Physical Robotiq 2F-85 grasp with verification
  - [x] Grasp orientation from vision
  - [x] Moving conveyor and feeder
  - [ ] Real objects (Google Scanned Objects) with defective variants
- [ ] **8.** Synthetic dataset with domain randomization
- [ ] **9.** YOLO detector + OK/NG defect classification
- [ ] **10.** Vision in the loop, REJECT bin for defects
- [ ] **11.** State-machine orchestration, failure recovery, 100-object long run
- [ ] **12.** Docker, CI

## Credits

UR5e and Robotiq 2F-85 models from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
(licenses in `ur5e_mujoco/mjcf/`). A Gazebo-only snapshot is tagged `v0.8-gazebo`.

## License

MIT
