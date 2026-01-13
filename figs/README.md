# Trajectory Visualization

This directory contains tools for visualizing trajectory planning results.

## Files

- `visualize_trajectories.py`: Python script to generate trajectory visualization
- `run_visualization.sh`: Shell script to run planning and visualization in one step
- `trajectory_data.txt`: Generated trajectory data (after running planning)
- `multi_car_planning.png`: Generated visualization output

## Usage

### Option 1: One-step execution (Recommended)

Run the shell script to execute planning and generate visualization:

```bash
cd figs
./run_visualization.sh
```

### Option 2: Step-by-step execution

1. **Run trajectory planning** (from the build directory):
   ```bash
   cd ../traj_opt_lib/build
   ./test_multi_car_planning
   ```

2. **Generate visualization**:
   ```bash
   cd ../figs
   python3 visualize_trajectories.py trajectory_data.txt multi_car_planning.png
   ```

## Output

The visualization will be saved as `multi_car_planning.png` with two subplots:

- **Left**: Multi-Vehicle Trajectory Paths (X-Y coordinates)
- **Right**: Velocity Profiles (Time vs Velocity)

Each vehicle is shown with:
- A colored trajectory line
- Dark gray rounded rectangle markers along the path

## Customization

You can modify the visualization by editing `visualize_trajectories.py`:

- Change colors: Edit the `colors` list
- Adjust marker style: Modify the `FancyBboxPatch` parameters
- Change figure size: Edit `figsize` in `plt.subplots()`
- Adjust DPI: Modify the `dpi` parameter in `plt.savefig()`

## Data Format

The `trajectory_data.txt` file contains:
- Number of vehicles
- For each vehicle:
  - Vehicle ID
  - Label
  - Number of trajectory points
  - Trajectory data (x, y, yaw, v, a, curvature, timestamp)