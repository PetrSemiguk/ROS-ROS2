# UR5e Smart Sorting Cell

Vision-guided pick-and-place cell built on **ROS 2**, **MoveIt 2** and **Gazebo Sim**.
A UR5e arm detects objects with an overhead camera, plans collision-free motions
and sorts them into bins, with automated quality inspection on the roadmap.

## Current capabilities
- UR5e + MoveIt 2 + Gazebo Sim, launched with a single command
- Overhead camera with pinhole-model pixel-to-world conversion (~3 mm error)
- Color-based object detection published on a ROS 2 topic
- Collision-aware planning (work table in the MoveIt planning scene)
- Simulated grasping via Gazebo DetachableJoint
- Operator panel: live top-down view, detected objects, robot status and log

## Architecture
| Node | Role |
|------|------|
| `cube_detector` | Detects objects in the camera image, publishes world coordinates on `/cubes` |
| `pick_cube` | MoveIt 2 action client: approach, grasp, transport, place |
| `add_table` | Adds static obstacles to the planning scene |
| `panel` | Operator UI: camera view, status, keyboard control |

## Quick start
    ros2 launch ur5e_sorter sorter_sim.launch.py
    # in the panel window: R / G / B to sort a cube

## Roadmap
- [x] **Stage 1–2:** UR5e + MoveIt 2 in simulation, pose-goal motion node
- [x] **Stage 3:** Overhead camera, object detection, pixel-to-world mapping
- [x] **Stage 4:** Perception-driven approach, single-command launch
- [x] **Stage 5:** Grasping and color sorting, operator panel
- [ ] **Stage 6 — Performance:** Cartesian and Pilz industrial motions, custom ROS 2 interfaces, YAML configuration, cycle-time benchmarking
- [ ] **Stage 7 — Realistic cell:** conveyor, scanned real-world objects, defective variants, vacuum gripper
- [ ] **Stage 8 — Synthetic data:** domain-randomized dataset with automatic ground-truth labels
- [ ] **Stage 9 — Learning-based perception:** YOLO object detection and defect / anomaly classification
- [ ] **Stage 10 — Vision integration:** class-based sorting, defect rejection, orientation-aware grasping
- [ ] **Stage 11 — Reliability:** state-machine orchestration, failure recovery, long-run metrics
- [ ] **Stage 12 — Delivery:** Docker, CI, documentation and demo

## Tech stack
ROS 2 · MoveIt 2 · Gazebo Sim · ros2_control · OpenCV · Python