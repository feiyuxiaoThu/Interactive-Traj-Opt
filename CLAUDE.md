# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a **Topology-Driven Interactive Trajectory Optimization** framework for multi-vehicle swarms (car-like robots). The system implements a two-stage optimization approach using MINCO (Minimum Control) trajectory representation with topological constraints for collision avoidance between vehicles.

**Paper**: Topology-Driven Trajectory Optimization for Modelling Controllable Interactions within Multi-Vehicle Scenarios (IROS 2025)

The repository has two main parts:
1. **ROS package** (`src/`) - Original ROS Noetic implementation for simulation
2. **traj_opt_lib** - Standalone C++ library with ROS dependencies removed

## Build Commands

### Main ROS Project

```bash
# From repository root
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash

# Run simulation (example with 8 vehicles)
roslaunch traj_planner swarm_8cars.launch
```

### Standalone Library (traj_opt_lib)

```bash
cd traj_opt_lib
mkdir build && cd build
cmake ..
make -j4

# Run tests
./test_kino_astar
./test_simple_planning
./test_multi_car_planning
```

### Dependencies

Required for both builds:
- `libompl-dev` - OMPL path planning library
- `libeigen3-dev` - Eigen matrix library
- `libglog-dev` - Google logging library

## Architecture

### Core Planning Pipeline

The planning system follows a **two-stage optimization** approach:

1. **Path Search Stage** - Either:
   - Kino A* search for kinodynamically feasible paths (`KinoAstar`)
   - SplineTrajectory for direct path generation (`SplineTrajectory`)

2. **Trajectory Optimization Stage** - Two passes:
   - **Stage 1**: Initial optimization with lower topology/obstacle weights
   - **Stage 2**: Refinement with higher weights for final trajectory

Key classes in `traj_opt_lib`:
- `Planner` (core/planner.h) - Main orchestrator
- `TrajectoryOptimizer` (optimization/traj_optimizer.h) - L-BFGS optimization with MINCO
- `KinoAstar` (path_searching/kino_astar.h) - Kinodynamic A* search
- `MinJerkOpt` (core/min_jerk_opt.h) - Minimum jerk trajectory optimization

### Trajectory Representation

The system uses **MINCO (Minimum Control)** trajectories - piece-wise polynomial trajectories represented by:
- Inner points (waypoints between start and goal)
- Time durations for each piece
- Boundary conditions (position, velocity, acceleration at start/end)

The optimization variables are the inner points and time durations, which are optimized using L-BFGS.

### Topological Constraints

The key innovation is the **topology-driven constraint** for multi-vehicle collision avoidance:
- Each pair of vehicles has a "topological decision" (who passes first)
- Encoded as a decision matrix with values 1 or -1
- The constraint ensures vehicles maintain their topological relationship throughout the trajectory

### Two Planning Modes

1. **Ego-Centric** (default): Each vehicle optimizes its own trajectory treating others as dynamic obstacles
2. **Full Cooperative**: All vehicles optimize simultaneously with coupled constraints

## Important Parameter Tuning

Parameters are highly sensitive to problem scale. Key settings:

- `traj_piece_duration`: Controls number of trajectory pieces (aim for 5-6 pieces total)
  - Total time / this value = number of pieces
- `wei_topo_stage1` / `wei_topo_stage2`: Topology constraint weights for each stage
- `wei_surround_stage1` / `wei_surround_stage2`: Dynamic obstacle avoidance weights
- Stage 1 uses lower weights; Stage 2 uses higher weights

In `traj_optimizer.cpp`:
- `arraygradt_container[id].setZero()` and `total_timecost = 0` disable time optimization in Stage 1
- Topology boundary "2.0" in cost calculation can be tuned based on swarm size

## Running Tests

The `traj_opt_lib/examples/` directory contains various test programs:

- `test_simple_planning` - Single vehicle planning
- `test_multi_car_planning` - Multiple vehicles with ego-centric planning
- `test_cooperative_planning` - Full cooperative optimization
- `test_selective_cooperation` - Selective vehicle cooperation
- `test_skip_kino` - Skip Kino A*, use SplineTrajectory only
- `test_kino_astar` - Test Kino A* path search in isolation

All tests use Google Logging (glog). Logs are written to `traj_opt_lib/logs/`.

## Coordinate System and Units

- **Coordinate system**: 2D plane (x, y) with yaw heading
- **Units**: meters (m), radians (rad), meters/second (m/s)
- **Map origin**: Configurable (default: -120, -120 for 240x240m map)
- **Vehicle model**: Rear-axle reference point with car_d_cr offset to center of mass

## Code Organization

### ROS Project (`src/`)
- `Minco/traj_planner/` - Main planner implementation (ROS-dependent)
- `swarm_bridge/` - Communication bridge between vehicles
- `simulator/` - Vehicle simulators (kinematics, laser scan, map generator)
- `mapping/` - Mapping utilities

### Standalone Library (`traj_opt_lib/`)
- `include/traj_opt/core/` - Core trajectory classes
- `include/traj_opt/path_searching/` - Path search algorithms
- `include/traj_opt/optimization/` - Trajectory optimizer
- `include/traj_opt/geometry/` - Geometric utilities (convex hull, root finding)
- `include/traj_opt/interfaces/` - Abstract interfaces
- `src/` - Implementation files
- `thirdparty/` - L-BFGS optimizer and odeint
