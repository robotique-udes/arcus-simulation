FROM ros:jazzy
SHELL ["/bin/bash", "-c"]

# -----------------------------
# Setup ROS environment in bashrc
# -----------------------------
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
RUN echo "if [ -f /sim_ws/install/setup.bash ]; then source /sim_ws/install/setup.bash; fi" >> ~/.bashrc

# -----------------------------
# Install dependencies
# -----------------------------
RUN apt-get -o Acquire::ForceIPv4=true update --fix-missing

RUN apt-get update && apt-get install -y \
    libasio-dev \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update --fix-missing && \
    apt-get install -y git \
    nano \
    wget \
    vim \
    tmux \
    python3-pip \
    python3-tk \
    libeigen3-dev \
    qt6-base-dev \
    qt6-base-dev-tools \
    qt6-tools-dev \
    qt6-tools-dev-tools \
    libgl1-mesa-dri \
    mesa-utils \
    libglu1-mesa \
    x11-apps \
    x11-apps xterm \
    clang-format \
    openssh-client \
    iputils-ping \
    libnss-mdns \
    ssh-askpass

RUN apt-get update --fix-missing && \
    apt-get install -y ros-$ROS_DISTRO-rviz2 \
    ros-$ROS_DISTRO-ackermann-msgs \
    ros-$ROS_DISTRO-nav-msgs \
    ros-$ROS_DISTRO-sensor-msgs \
    ros-$ROS_DISTRO-geometry-msgs \
    ros-$ROS_DISTRO-std-msgs \
    ros-$ROS_DISTRO-tf2 \
    ros-$ROS_DISTRO-tf2-ros \
    ros-$ROS_DISTRO-tf2-geometry-msgs \
    ros-$ROS_DISTRO-navigation2 \
    ros-$ROS_DISTRO-nav2-bringup \
    ros-$ROS_DISTRO-nav2-amcl \
    ros-$ROS_DISTRO-robot-localization \
    ros-$ROS_DISTRO-xacro \
    ros-$ROS_DISTRO-zed-msgs \
    ros-$ROS_DISTRO-zed-description \
    ros-$ROS_DISTRO-udp-msgs \
    ros-$ROS_DISTRO-teleop-twist-keyboard \
    ros-$ROS_DISTRO-joy-teleop \
    ros-$ROS_DISTRO-joy \
    ros-$ROS_DISTRO-rmw-cyclonedds-cpp \
    ros-$ROS_DISTRO-joint-state-publisher \
    ros-$ROS_DISTRO-foxglove-bridge \
    ros-$ROS_DISTRO-rtabmap-ros

RUN apt install -y cython3 \
    python3-transforms3d \
    python3-scipy \
    python3-pyglet \
    python3-pillow \
    python3-matplotlib \
    python3-websockets

RUN curl -LsSf https://astral.sh/uv/install.sh | sh

RUN echo "export RCUTILS_COLORIZED_OUTPUT=1 " >> ~/.bashrc

ENV PYTHONPATH=/sim_ws/src/arcus/range_libc/pywrapper:${PYTHONPATH}

RUN echo -e "b() { \n    source /opt/ros/$ROS_DISTRO/setup.bash\n    cd /sim_ws || exit \n   colcon build --packages-select range_libc --cmake-args -DWITH_CUDA=OFF \n colcon build --packages-select particle_filter --cmake-args -DWITH_CUDA=OFF \n colcon build "$@" --symlink-install\n    source install/local_setup.bash\n   \n}" >> ~/.bashrc

RUN sed -i 's/#force_color_prompt=yes/force_color_prompt=yes/' ~/.bashrc && \
    sed -i '/if \[ "$color_prompt" = yes \]; then/,/else/ s/\[01;32m\\\]/[01;35m\\]/; /if \[ "$color_prompt" = yes \]; then/,/else/ s/\[01;34m\\\]/[01;36m\\]/' ~/.bashrc


# -----------------------------
# Setup entrypoint
# -----------------------------
ENTRYPOINT ["/sim_ws/src/scripts/entrypoint.sh"]
CMD ["bash"]
