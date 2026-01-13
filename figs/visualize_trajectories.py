#!/usr/bin/env python3
"""
Trajectory Visualization Script
Reads trajectory data from a text file and generates visualization plots.
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import sys

def load_trajectory_data(filename):
    """
    Load trajectory data from text file.
    
    Args:
        filename: Path to the trajectory data file
        
    Returns:
        List of dictionaries containing trajectory data for each vehicle
    """
    trajectories = []
    
    with open(filename, 'r') as f:
        lines = f.readlines()
    
    current_vehicle = None
    current_data = []
    
    for line in lines:
        line = line.strip()
        
        # Skip comments and empty lines
        if line.startswith('#') or not line:
            continue
        
        # Parse vehicle metadata
        if line.startswith('num_vehicles:'):
            num_vehicles = int(line.split(':')[1].strip())
        
        elif line.startswith('vehicle_id:'):
            # Save previous vehicle data if exists
            if current_vehicle is not None:
                current_vehicle['data'] = current_data
                trajectories.append(current_vehicle)
            
            # Start new vehicle
            current_vehicle = {
                'id': int(line.split(':')[1].strip()),
                'label': '',
                'data': []
            }
            current_data = []
        
        elif line.startswith('label:'):
            current_vehicle['label'] = line.split(':', 1)[1].strip()
        
        elif line.startswith('num_points:'):
            current_vehicle['num_points'] = int(line.split(':')[1].strip())
        
        else:
            # Parse trajectory point data
            parts = line.split(', ')
            if len(parts) >= 7:
                point = {
                    'x': float(parts[0]),
                    'y': float(parts[1]),
                    'yaw': float(parts[2]),
                    'v': float(parts[3]),
                    'a': float(parts[4]),
                    'curvature': float(parts[5]),
                    'timestamp': float(parts[6])
                }
                current_data.append(point)
    
    # Save last vehicle data
    if current_vehicle is not None:
        current_vehicle['data'] = current_data
        trajectories.append(current_vehicle)
    
    return trajectories

def visualize_trajectories(trajectories, output_file='trajectory_visualization.png'):
    """
    Create visualization of trajectories.
    
    Args:
        trajectories: List of trajectory dictionaries
        output_file: Path to save the output image
    """
    # Color palette for different vehicles
    colors = ['#FF0000', '#0000FF', '#00FF00', '#FFA500', '#800080', '#00CED1', '#FF1493', '#FFD700']
    
    # Create figure with two subplots
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(14, 6))
    
    # Set overall title
    num_vehicles = len(trajectories)
    fig.suptitle(f'{num_vehicles}-Car Planning', fontsize=16, fontweight='bold')
    
    # ==================== Left Subplot: Trajectory Paths ====================
    ax1.set_title('Multi-Vehicle Trajectory Paths', fontsize=12, fontweight='bold')
    ax1.set_xlabel('X (m)', fontsize=10)
    ax1.set_ylabel('Y (m)', fontsize=10)
    ax1.grid(True, linestyle='--', alpha=0.6)
    ax1.axis('equal')
    
    # Plot each vehicle's trajectory
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        if not data:
            continue
        
        # Extract coordinates
        x = [p['x'] for p in data]
        y = [p['y'] for p in data]
        
        # Get color for this vehicle
        color = colors[idx % len(colors)]
        
        # Plot trajectory line (thick red line)
        ax1.plot(x, y, color=color, linewidth=3, label=traj['label'])
        
        # Plot markers (dark gray rounded rectangles)
        markers_step = max(1, len(data) // 10)  # Plot every 10th point
        for i in range(0, len(data), markers_step):
            # Create rounded rectangle marker
            marker = FancyBboxPatch(
                (x[i] - 1.5, y[i] - 0.75),  # Bottom-left corner
                3.0, 0.75,  # Width, height
                boxstyle="round,pad=0.1",
                facecolor='#404040',
                edgecolor='#202020',
                linewidth=1,
                zorder=10
            )
            ax1.add_patch(marker)
    
    ax1.legend(loc='best', fontsize=9)
    
    # ==================== Right Subplot: Velocity Profiles ====================
    ax2.set_title('Velocity Profiles', fontsize=12, fontweight='bold')
    ax2.set_xlabel('Time (s)', fontsize=10)
    ax2.set_ylabel('Velocity (m/s)', fontsize=10)
    ax2.grid(True, linestyle='--', alpha=0.6)
    
    # Plot each vehicle's velocity profile
    for idx, traj in enumerate(trajectories):
        data = traj['data']
        if not data:
            continue
        
        # Extract time and velocity
        time = [p['timestamp'] for p in data]
        velocity = [p['v'] for p in data]
        
        # Get color for this vehicle
        color = colors[idx % len(colors)]
        
        # Plot velocity line (thick line)
        ax2.plot(time, velocity, color=color, linewidth=3, label=traj['label'])
        
        # Plot markers (dark gray rounded rectangles)
        markers_step = max(1, len(data) // 10)
        for i in range(0, len(data), markers_step):
            # Create rounded rectangle marker
            marker = FancyBboxPatch(
                (time[i] - 0.5, velocity[i] - 0.1),  # Bottom-left corner
                1.0, 0.2,  # Width, height
                boxstyle="round,pad=0.1",
                facecolor='#404040',
                edgecolor='#202020',
                linewidth=1,
                zorder=10
            )
            ax2.add_patch(marker)
    
    ax2.legend(loc='best', fontsize=9)
    
    # Adjust layout
    plt.tight_layout()
    
    # Save figure
    plt.savefig(output_file, dpi=100, bbox_inches='tight')
    print(f"Visualization saved to: {output_file}")
    
    # Close figure
    plt.close()

def main():
    """Main function."""
    if len(sys.argv) < 2:
        print("Usage: python visualize_trajectories.py <input_file> [output_file]")
        print("Example: python visualize_trajectories.py trajectory_data.txt multi_car_planning.png")
        sys.exit(1)
    
    input_file = sys.argv[1]
    output_file = sys.argv[2] if len(sys.argv) > 2 else 'trajectory_visualization.png'
    
    # Load trajectory data
    print(f"Loading trajectory data from: {input_file}")
    trajectories = load_trajectory_data(input_file)
    print(f"Loaded {len(trajectories)} vehicle trajectories")
    
    # Generate visualization
    print("Generating visualization...")
    visualize_trajectories(trajectories, output_file)
    print("Done!")

if __name__ == '__main__':
    main()