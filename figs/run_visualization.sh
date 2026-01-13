#!/bin/bash
# Script to run trajectory planning and generate visualization

# Colors for output
GREEN='\033[0;32m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

echo -e "${BLUE}========================================${NC}"
echo -e "${BLUE}Trajectory Planning & Visualization${NC}"
echo -e "${BLUE}========================================${NC}"

# Get script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
BUILD_DIR="$SCRIPT_DIR/../traj_opt_lib/build"
DATA_FILE="$SCRIPT_DIR/trajectory_data.txt"
OUTPUT_FILE="$SCRIPT_DIR/multi_car_planning.png"

# Step 1: Run trajectory planning
echo -e "\n${GREEN}[1/3] Running trajectory planning...${NC}"
cd "$BUILD_DIR"
./test_multi_car_planning > /dev/null 2>&1

if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ Trajectory planning completed${NC}"
else
    echo -e "✗ Trajectory planning failed"
    exit 1
fi

# Step 2: Check if data file was generated
echo -e "\n${GREEN}[2/3] Checking trajectory data file...${NC}"
if [ -f "$DATA_FILE" ]; then
    echo -e "${GREEN}✓ Data file found: $DATA_FILE${NC}"
else
    echo -e "✗ Data file not found: $DATA_FILE"
    exit 1
fi

# Step 3: Run visualization
echo -e "\n${GREEN}[3/3] Generating visualization...${NC}"
cd "$SCRIPT_DIR"
python3 visualize_trajectories.py "$DATA_FILE" "$OUTPUT_FILE"

if [ $? -eq 0 ]; then
    echo -e "${GREEN}✓ Visualization completed${NC}"
    echo -e "\n${GREEN}Output file: $OUTPUT_FILE${NC}"
else
    echo -e "✗ Visualization failed"
    exit 1
fi

echo -e "\n${BLUE}========================================${NC}"
echo -e "${GREEN}All tasks completed successfully!${NC}"
echo -e "${BLUE}========================================${NC}"
