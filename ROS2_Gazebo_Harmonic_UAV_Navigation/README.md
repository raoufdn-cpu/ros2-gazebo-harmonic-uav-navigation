# Autonomous UAV Navigation & Obstacle Avoidance

**ROS 2 | Gazebo Harmonic | C++17 | MAVROS | ArduPilot SITL**

An engineering project developed during my R&D internship to explore autonomous multirotor navigation using a forward-facing simulated TF-Luna-style rangefinder. The software combines sensor processing, local route planning, guarded motion and obstacle avoidance in Gazebo Harmonic.

## Overview

Instead of relying on a full 360-degree LiDAR, the project investigates how a single forward-facing range sensor can be used for navigation through active scanning and local replanning. The UAV observes its surroundings, selects a feasible local route and advances toward a configured goal.

The code is intended for simulation and research. It is not a certified physical-aircraft safety system.

## Main Features

- ROS 2 C++ mission node with MAVROS communication and ArduCopter SITL integration.
- Gazebo Harmonic sensor simulation using a forward-facing rangefinder geometry.
- Active scanning, local obstacle representation and guarded route selection.
- Velocity and heading control through autopilot setpoints.
- Obstacle detection, stopping and replanning based on available measurements.
- Telemetry and sensor-data freshness checks, status reporting and abort handling.
- Visualization markers and configurable ROS parameters.
- ROS-independent C++ navigation-core tests.

## Software Architecture

The Gazebo sensor stream is bridged to ROS 2 using `ros_gz_bridge`. The navigation node combines the range observations with vehicle telemetry, processes them through a separate C++ navigation core, and exchanges navigation commands and status information through MAVROS.

| Component | Purpose |
| --- | --- |
| `src/nav_node.cpp` | ROS 2 integration, sensor subscriptions, mission management, MAVROS communication and status reporting. |
| `include/tfluna_guided_nav/core.hpp` | ROS-independent navigation and obstacle-processing logic. |
| `config/nav.yaml` | Configurable navigation and simulation parameters. |
| `config/bridge.yaml` | Gazebo-to-ROS 2 sensor bridge configuration. |
| `gazebo/front_lidar_fragment.xml` | Simulated forward rangefinder geometry. |
| `scripts/choose_goal` | Goal-selection utility. |
| `test/core_test.cpp` | Regression tests for the navigation core. |
| `docs/` | Design notes, prior test results, assumptions and known limitations. |

## Demonstration Videos

| Recording | Video |
| --- | --- |
| ROS 2 autonomous navigation in Gazebo Harmonic | [navigation_ros2_gazebo.mp4](videos/navigation_ros2_gazebo.mp4) |
| Post-mission review of navigation results | [navigation_postmission.mp4](videos/navigation_postmission.mp4) |

These are original project recordings extracted from my engineering portfolio. The videos illustrate the existing simulation work; they are not new integration tests of this exact archived revision.

## Development Environment

- ROS 2 and C++17
- Gazebo Harmonic
- MAVROS and ArduPilot / ArduCopter SITL
- ros_gz_bridge
- ament_cmake

This repository includes the ROS 2 package and sensor configuration fragment. The Gazebo world, full vehicle model, ArduPilot SITL environment and MAVROS setup are external dependencies and are not bundled.

## Test Results

The independent navigation core was rebuilt using C++17 with strict compiler warnings, and the existing regression suite was executed successfully for this packaged revision.

| Test | Result |
| --- | --- |
| Open-space goal navigation | Passed |
| Single and staggered obstacle cases | Passed |
| Heading wraparound and simulated lag/drift | Passed |
| Sparse sensor/pose updates | Passed |
| Sensor dropout and enclosed-route handling | Passed |
| Full regression suite | **56,192 assertions passed** |

The assertion count includes repeated per-step checks, not 56,192 independent test scenarios. The latest full ROS 2 build and integrated Gazebo/SITL run were not performed during packaging. See [TEST_RESULTS.txt](docs/TEST_RESULTS.txt) and [DESIGN.md](docs/DESIGN.md) for further context.

## Important Limitations

- The simulated sensor geometry is not a full optical model of the physical TF-Luna.
- Single-sensor measurements cannot establish full three-dimensional obstacle coverage or guarantee clearance.
- The included relaxed Gazebo configuration is intended only for simulation. It must not be used unchanged on a real aircraft.
- Hardware validation and verified braking and safety limits are outside the scope of this package.

## Engineering Skills

Autonomous navigation · ROS 2 development · C++ · sensor processing · robotics simulation · MAVROS · embedded flight-system integration · regression testing · technical documentation

## Portfolio

**Abderraouf Nettour** — Electrical and Electronics Engineering  
[GitHub profile](https://github.com/raoufdn-cpu)

## License

The original package license is retained: [Apache License 2.0](LICENSE).
