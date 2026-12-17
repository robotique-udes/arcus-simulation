#!/bin/bash
# entrypoint.sh

cd /sim_ws/src/roboracer_sim && uv sync

python3 /sim_ws/src/arcus/range_libc/pywrapper/setup.py build_ext --inplace

chmod +x /sim_ws/src/arcus/scripts/lint-apply.sh

# Source ROS setup
source /opt/ros/humble/setup.bash
source /sim_ws/install/setup.bash

# Keep container alive with bash
exec "$@"

