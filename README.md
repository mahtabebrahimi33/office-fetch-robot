# Office Fetch Robot

A ROS 2-based autonomous mobile robot project developed at the University of Bonn. The project focuses on indoor office navigation, systematic object search, and visual recognition of requested objects in a Gazebo simulation.

> **Development status:** This is an ongoing academic project. The README distinguishes implemented components from work that is still being developed; the repository will be expanded as the implementation is cleaned and prepared for release.

## Project overview

The robot operates in a simulated office environment. The current software work combines localization, LiDAR-based occupancy mapping, grid-based path planning, waypoint navigation, search coordination, and camera-based object detection.

The current object retrieval objective is to navigate to find a requested object and recognize it visually. Physical grasping or manipulation is not part of the stated project scope.

## Current software components

| Component | Current approach | Status |
|---|---|---|
| Localization | ArUco marker pose estimates fused with wheel odometry using an Extended Kalman Filter (EKF) | Implemented; evaluation and tuning continue |
| Mapping | 2D LiDAR occupancy grid using log-odds updates | Implemented; integration and validation continue |
| Global planning | A* on an inflated occupancy grid | Implemented; robustness improvements remain |
| Navigation control | Lookahead waypoint tracking with proportional heading control | Implemented; controller is a simplified lookahead method, not the full curvature-based Pure Pursuit formulation |
| Search coordination | BFS reachability filtering and zigzag/boustrophedon waypoint ordering | Early implementation; integration and testing continue |
| Object detection | HSV color segmentation and contour-based geometric shape classification | Early implementation; robustness and integration are being improved |

These descriptions reflect the current code review and should not be interpreted as a claim of fully validated end-to-end performance.

## ROS 2 package architecture

| Package | Responsibility |
|---|---|
| `aruco_localization` | ArUco marker detection and EKF localization |
| `occupancy_mapping` | LiDAR occupancy grid mapping |
| `path_planning` | A* path planning |
| `robot_control` | Lookahead waypoint tracking and velocity control |
| `search_strategy` | Reachability analysis and zigzag search |
| `object_detection` | Color segmentation and shape classification |
| `office_robot_bringup` | Application launch configuration |

## Technology

- ROS 2 Jazzy
- Python
- Gazebo / Gazebo Sim
- OpenCV
- NumPy
- Nav and geometry message interfaces
- TF2

## Simulation and test objects

Five self-contained SDF test models have been created for visual testing:

- Red cube
- Red book
- Green book
- Green sphere
- Red cup

They have so far been spawned and repositioned manually using Gazebo services in the office simulation. They are **not yet automatically spawned by the project launch files**. A repeatable benchmark spawning/reset tool is planned.

The object detection catalog also defines a green cup target, but a corresponding SDF test model has not yet been identified.

## Building and launching the application

The application is organized into seven ROS 2 packages. All seven packages have built successfully, and their executable registrations and launch-file discovery have been verified. The full workspace builds successfully with ROS 2 Jazzy. A runtime regression test after the package reorganization is still pending.

Build the application with ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/office-fetch-robot
colcon build --symlink-install
source install/setup.bash
```

Start the university simulation separately, then launch the application with the marker CSV path:

```bash
ros2 launch office_robot_bringup office_robot.launch.py \
  marker_csv_path:=/absolute/path/to/aruco_marker_corners_world.csv
```

The application launch file starts seven nodes: ArUco detector, EKF localizer, occupancy mapper, A* path planner, lookahead waypoint controller, search controller, and color detector.

The Gazebo simulation framework is an external dependency and is not included in this repository.

## Repository contents

The public portfolio repository is being prepared as a clean selection of the project's own ROS 2 application code and supporting test assets. The original university simulation framework is maintained separately as an upstream dependency. University-provided simulation files and assets will not be republished here unless their reuse terms permit it and the required attribution is included.

## Development roadmap

- [x] Separate the robot application packages from the university simulation framework.
- [ ] Remove machine-specific absolute paths and move configuration into package-share/config locations.
- [x] Create seven ROS 2 packages, register their executables, and configure the bringup launch file.
- [x] Include the search controller and object detector in the bringup launch configuration.
- [x] Run a full-workspace build with ROS 2 Jazzy.
- [ ] Run a runtime regression test after package reorganization.
- [ ] Add repeatable Gazebo object spawning and reset scripts for benchmarking.
- [ ] Separate benchmark ground truth from all robot-facing topics and search inputs.
- [ ] Add reproducible setup instructions, screenshots, and a demonstration video.
- [ ] Add tests and document known limitations.

## Academic context

Developed as part of the M.Sc. programme in Geodetic Engineering (Mobile Sensing and Robotics) at the University of Bonn.

---

This repository is a work in progress. Features and documentation will be updated as development and validation proceed.
