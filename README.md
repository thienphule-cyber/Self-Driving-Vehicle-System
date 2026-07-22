# Web-Based Autonomous Vehicle Simulation Platform

A browser-based simulation platform for developing, testing, and evaluating
autonomous vehicle navigation algorithms — built from scratch without relying
on specialized robotics frameworks such as ROS2, Gazebo, or RViz.

## Overview

This project implements a full simulation stack for autonomous ground vehicles,
including:

- Vehicle kinematic models (Differential Drive, Ackermann Steering)
- Virtual sensors (LiDAR, Camera, IMU, Encoder)
- Obstacle detection and avoidance
- Mapping and localization
- Path planning algorithms (A*, Dijkstra, RRT)
- Real-time motion control and state updates
- Interactive web-based visualization of vehicle state, sensor data, and trajectories
- Performance metrics collection for algorithm comparison

The platform does not aim to match the physical fidelity of engines like Gazebo,
but focuses on the algorithmic layer of autonomous vehicle systems, with the
benefit of running entirely in a modern web browser — no installation required.

## Architecture

- **Backend (Python):** Simulation engine (`backend/core/`) responsible for
  vehicle dynamics, world state, and the simulation loop. An API layer
  (`backend/api/`) exposes simulation state and accepts control commands.
- **Frontend (HTML/CSS/JavaScript):** A vanilla web client that communicates
  with the backend API to render the simulation in real time using the
  Canvas API.

## Development Stages

The project is built incrementally, from a minimal simulation core up to
more advanced features:

- **Stage 0:** Simulation core foundation (fixed-timestep loop, kinematic
  model, basic 2D rendering, keyboard control)
- **Stage 1:** Virtual sensors (LiDAR, Encoder, IMU)
- **Stage 2:** Localization with a known map (odometry + sensor fusion)
- **Stage 3:** Path planning (Dijkstra, A*, RRT)
- **Stage 4:** Trajectory following and dynamic obstacle avoidance
- **Stage 5:** Mapping (occupancy grid, simplified SLAM)
- **Stage 6:** Virtual camera (2D synthetic view, or 3D rendering if scope expands)
- **Stage 7:** Analytics dashboard and algorithm benchmarking

## Project Structure
av-sim-platform/
├── backend/
│   ├── core/          # Simulation engine (vehicle, world, state)
│   ├── api/            # API layer (server, routes)
│   ├── tests/          # Unit tests
│   ├── main.py          # Backend entry point
│   └── requirements.txt
├── frontend/
│   ├── index.html
│   ├── css/
│   └── js/
└── docs/               # Stage-by-stage development notes

## Getting Started

> Setup instructions will be added once Stage 0 implementation is complete.

## License

TBD