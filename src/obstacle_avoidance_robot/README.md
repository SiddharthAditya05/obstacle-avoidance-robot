# Autonomous Obstacle Avoiding Robot
### ROS2 Jazzy + Gazebo Harmonic Simulation

A fully autonomous obstacle avoiding robot built in ROS2 Jazzy
and simulated in Gazebo Harmonic. The robot uses a 360 degree
LiDAR sensor to detect obstacles and automatically navigates
around them using a reactive state machine algorithm.

---

## Features

- Full 360 degree LiDAR obstacle detection
- Reactive state machine (FORWARD / CAUTIOUS / TURNING)
- Sector based scan analysis
- Configurable speed and detection parameters at runtime
- RViz2 visualization support
- Modular launch file system

---

## Tech Stack

| Technology    | Version  | Purpose                   |
|---------------|----------|---------------------------|
| Ubuntu        | 24.04    | Operating System          |
| ROS2          | Jazzy    | Robot middleware          |
| Gazebo        | Harmonic | 3D Physics Simulation     |
| Python        | 3.12     | Node programming language |
| URDF/Xacro    | —        | Robot description         |
| ros_gz_bridge | Jazzy    | ROS2-Gazebo communication |

---

## Project Structure
Every 10Hz:

Read 360 degree LiDAR scan
Extract front sector
Find minimum distance in front

if min_distance < 0.35m  → ROTATE away
elif min_distance < 0.6m → SLOW DOWN
else                     → MOVE FORWARD
---

## Author

**Siddharth**
B.Tech CSAI — IIIT Delhi
Roll No: 2024552

---

## License

MIT License
