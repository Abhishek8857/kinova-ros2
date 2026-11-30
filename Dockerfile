ARG ROS_DISTRO=humble 
FROM osrf/ros:${ROS_DISTRO}-desktop

# Source the workspace
RUN echo "source /colcon_ws/install/setup.bash" >> ~/.bashrc

# Use bash for all RUN commands after this line
SHELL ["/bin/bash", "-c"]

# Set the ROS Domain ID and Middleware
ENV ROS_DOMAIN_ID=0 \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp 

# Install required dependencies
RUN apt-get update && apt-get install -y \
    wget \
    lsb-release \
    gnupg \
    build-essential \
    cmake \
    ament-cmake \
    python3-pip \
    python3-colcon-common-extensions \
    python3-vcstool \
    ros-dev-tools \
    nlohmann-json3-dev \
    # Dependancies for ros2_kortex
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-topic-based-ros2-control \
    ros-${ROS_DISTRO}-tf-transformations \
    ros-${ROS_DISTRO}-kortex-api \
    ros-${ROS_DISTRO}-kortex-bringup \
    ros-${ROS_DISTRO}-kortex-description \
    ros-${ROS_DISTRO}-kortex-driver \
    ros-${ROS_DISTRO}-kinova-gen3-7dof-robotiq-2f-85-moveit-config \
    ros-${ROS_DISTRO}-robotiq-description \
    # Dependancies for ros2_kortex_vision
    gstreamer1.0-tools\
    gstreamer1.0-libav \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    libgstreamer-plugins-good1.0-dev \
    gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-base \
    ros-${ROS_DISTRO}-depth-image-proc \
    # clear all the cache and index files
    && apt-get clean && rm -rf /var/lib/apt/lists/*

# Fix missing update
RUN apt-get update --fix-missing -y

# Copy the entire colcon_ws  and overlay_ws directory with the submodule into the Docker image
COPY colcon_ws/ /colcon_ws/
WORKDIR /colcon_ws/

# Import sources first so rosdep can resolve dependencies from every package.
RUN vcs import src --skip-existing --input src/required.repos

# Install dependencies after importing all source repositories.
RUN rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -r -y

RUN source /opt/ros/${ROS_DISTRO}/setup.bash && colcon build --symlink-install

# Copy contents in overlay ws
COPY overlay_ws/ /overlay_ws/
WORKDIR /overlay_ws/

RUN rosdep install --from-paths src --ignore-src --rosdistro ${ROS_DISTRO} -r -y

RUN source /colcon_ws/install/setup.bash && \
    colcon build --event-handlers desktop_notification- status- --cmake-args -DCMAKE_BUILD_TYPE=Release --symlink-install

