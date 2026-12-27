#!/bin/bash
# entrypoint.sh

# uv installs to ~/.local/bin, which isn't on the entrypoint's PATH
export PATH="/root/.local/bin:$PATH"

SIM_DIR=/sim_ws/src/roboracer_sim
if grep -qs '^name = "roboracer-sim"' "$SIM_DIR/pyproject.toml" && grep -qs 'mujoco' "$SIM_DIR/pyproject.toml"; then
    (cd "$SIM_DIR" && uv sync)
else
    echo "WARNING: $SIM_DIR is missing or not the real RoboRacer Sim (submodule not checked out)." >&2
    echo "         Outside of the docker, in arcus-simulation, run: git submodule update --init --recursive" >&2
    echo "         then restart the container. The roboracer_bridge launch will fail until then." >&2
fi

# /sim_ws/src/arcus is the driving stack of this container: arcus (arcus-2d) or arcus-3D (arcus-3d)
if [ -d /sim_ws/src/arcus/range_libc/pywrapper ]; then  # arcus (2D) only
    (cd /sim_ws/src/arcus/range_libc/pywrapper && python3 setup.py build_ext --inplace)
fi

if [ -f /sim_ws/src/arcus/scripts/lint-apply.sh ]; then
    chmod +x /sim_ws/src/arcus/scripts/lint-apply.sh
fi

# Source ROS setup
source /opt/ros/$ROS_DISTRO/setup.bash
[ -f /sim_ws/install/setup.bash ] && source /sim_ws/install/setup.bash

# Keep container alive with bash
exec "$@"

