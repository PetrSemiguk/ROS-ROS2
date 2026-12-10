# UR5e Color Sorter (ROS 2 + Gazebo)

A UR5e robotic arm sorts colored cubes into bins in a Gazebo simulation.

**Stack:** ROS 2 Lyrical, Gazebo Jetty, MoveIt 2, Python, OpenCV.

## Status
- [x] Stage 0: repository and workspace setup
- [x] Stage 1: UR5e in Gazebo + MoveIt
- [ ] Stage 2: Python node for arm motion
- [ ] Stage 3: world and computer vision
- [ ] Stage 4: pick and place one cube
- [ ] Stage 5: full color sorting

## Quick start (Stage 1)
```bash
sudo apt install ros-lyrical-moveit ros-lyrical-ur ros-lyrical-ur-moveit-config ros-lyrical-ur-simulation-gz
LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb ros2 launch ur_simulation_gz ur_sim_moveit.launch.py
```
