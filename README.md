<div align="center">

# 2WD Autonomous Robot Simulation (PJ1)
Waypoint Navigation, Camera-Based Gate Correction, and On-the-Move Target Capture

`ROS 2 Jazzy` `Gazebo Harmonic` `Ubuntu 24.04` `OpenCV` `Python`

</div>

## Table of Contents
- [Overview](#overview)
- [System Architecture](#system-architecture)
- [Visual Showcase](#visual-showcase)
- [Robot Design](#robot-design)
- [Core Features](#core-features)
- [Repository Structure](#repository-structure)
- [Prerequisites and Dependencies](#prerequisites-and-dependencies)
- [Installation and Build](#installation-and-build)
- [Execution Guide](#execution-guide)
- [ROS 2 Interface and Node Reference](#ros-2-interface-and-node-reference)
- [Mission Verification and Evaluation](#mission-verification-and-evaluation)
- [License](#license)

## Overview
This repository contains the simulation of a two-wheel-drive (2WD) differential robot in ROS 2 Jazzy and Gazebo Harmonic, visualized in RViz2. It is the midterm Project-1 of Arsitektur Sistem Robot Cerdas (RET502).

The robot runs a 3 x 3 m arena counter-clockwise:
1. Passes three ball sections, keeping red balls on its left and green balls on its right.
2. Captures a blue box and a green box with its camera without stopping.
3. Returns to the blue start area and stops there.

## System Architecture
```mermaid
flowchart TD
    GZ[Gazebo Harmonic] -->|camera, IMU, joint states, clock| BR[ros_gz_bridge]
    BR -->|/cmd_vel| GZ
    BR -->|/joint_states, /imu/data| ODO[encoder_odometry]
    BR -->|/camera/image_raw| VIS[vision_node]
    ODO -->|/odom| NAV[navigator]
    ODO -->|/odom| VIS
    BR -->|/imu/data| NAV
    VIS -->|/vision/detections| NAV
    NAV -->|/nav/phase, /capture/request, /capture/targets| VIS
    NAV -->|/cmd_vel| BR
    ODO -->|/odom_path, TF| RV[RViz2]
    NAV -->|/plan| RV
    VIS -->|/camera/annotated, /capture/last, /capture_markers| RV

