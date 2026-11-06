#!/usr/bin/env bash
# Source ROS and the Humanoi workspace (if built) before running the container command
set -e
source /opt/ros/jazzy/setup.bash
source /opt/astra_ws/install/setup.bash   # Astra Pro camera driver (built into the image)
if [ -f /humanoi_ws/install/setup.bash ]; then
  source /humanoi_ws/install/setup.bash
fi
exec "$@"
