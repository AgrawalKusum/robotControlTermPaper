#!/bin/bash
# Simple automation for build, source, and launch

# Exit on any error
set -e  

# Build the workspace
echo "Building workspace..."
colcon build --symlink-install

# Source the workspace
echo "Sourcing setup files..."
source install/setup.bash
export TURTLEBOT3_MODEL=waffle_pi
# Optional: pass package and launch file as arguments
if [ "$#" -ne 2 ]; then
    echo "Usage: ./run_ros.sh <package_name> <launch_file>"
    exit 1
fi

PACKAGE=$1
LAUNCH_FILE=$2

# Run the launch file
echo "Launching $PACKAGE/$LAUNCH_FILE..."
ros2 launch $PACKAGE $LAUNCH_FILE

#./run_ros.sh multi_tb3_launcher multi_tb3_world.launch.py
#for gui: gz sim -g after sourcing
#