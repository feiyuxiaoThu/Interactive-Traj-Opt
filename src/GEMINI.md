# Interactive Trajectory Optimization (ROS Project)

## Project Overview

This is a ROS-based project focused on interactive trajectory optimization, likely for autonomous vehicles or multi-agent swarms. It appears to implement the "Minco" (Minimum Control) trajectory framework, facilitating planning, simulation, and swarm coordination.

### Key Packages

*   **`traj_planner` (`Minco/traj_planner`)**: The core planning package. It handles multi-car management, trajectory generation, optimization, and re-planning state machines.
    *   **Features:** Kinodynamic A* (`kino_astar`), Raycasting, Trajectory Optimization (`traj_optimizer`), Re-planning FSM (`replan_fsm`).
    *   **Dependencies:** `OMPL`, `Eigen3`, `PCL`, `decomp_ros_utils`.
*   **`simulator`**: Provides simulation capabilities.
    *   `kinematics_simulator`: Simulates vehicle kinematics.
    *   `laser_simulator`: Generates simulated laser scans from a global point cloud map based on odometry.
    *   `map_generator`: Tools for generating maps (likely random forests or similar environments).
*   **`mapping`**: Handles mapping functionalities, likely maintaining the occupancy or cost map for planners.
*   **`swarm_bridge`**: Facilitates communication or data bridging for swarm applications.
*   **`utils`**:
    *   `DecompROS`: Utilities for convex decomposition of free space (Ellipsoids, Polyhedrons), essential for safe trajectory generation.
    *   `catkin_simple`: A catkin wrapper to simplify `CMakeLists.txt`.

## Building and Running

### Prerequisites

*   **ROS:** (e.g., Melodic, Noetic)
*   **System Dependencies:** `Eigen3`, `OpenMP`, `PCL`, `OMPL`.

### Build Steps

This project is a standard Catkin workspace. From the workspace root (one level up from this `src` directory):

```bash
# Initialize workspace (if new)
catkin_init_workspace src

# Build the project
catkin_make
# OR if using catkin_tools
catkin build

# Source the environment
source devel/setup.bash
```

### Running Simulations

Launch files are located in the `launch/` directories of respective packages.

**Trajectory Planner / Swarm Demos:**
```bash
# Example swarm launches found in Minco/traj_planner/launch/
roslaunch traj_planner swarm_8cars.launch
roslaunch traj_planner swarm_12cars.launch
roslaunch traj_planner swarm_24cars.launch
```

**Laser Simulator:**
```bash
roslaunch laser_simulator laser_sim.launch
roslaunch laser_simulator play_bag.launch
```

## Development Conventions

*   **Language:** C++ (C++14 standard), Python (auxiliary scripts).
*   **Build System:** `catkin` (with `catkin_simple` macro usage).
*   **Code Style:** Standard ROS C++ style seems implied. 
*   **Configuration:** 
    *   Launch parameters are often found in `*.yaml` files (e.g., `simulator/laser_simulator/launch/params.yaml`).
    *   VS Code settings (`.vscode`) are present, suggesting it's the preferred editor.

## Directory Structure Highlights

*   `Minco/`: Contains the main planner implementation (`traj_planner`).
*   `simulator/`: Simulation tools (`laser_sim`, `kinematics_sim`).
*   `mapping/`: Mapping logic.
*   `utils/`: Helper libraries (`DecompROS`, `catkin_simple`).
*   `swarm_bridge/`: Swarm coordination.
