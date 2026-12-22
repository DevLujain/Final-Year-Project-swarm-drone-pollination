# Stage 17 simulation image: ROS 2 Jazzy + Gazebo Harmonic + the Python
# packages the nodes import. All free and open source.
# The project code is NOT copied in: it is mounted from the PC at run time,
# so the image never needs rebuilding when the code changes.
#   build:  docker build -t stage17:jazzy .
FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-ros-gz \
        ros-jazzy-cv-bridge \
        python3-opencv \
        python3-numpy \
        python3-yaml \
        python3-flask \
        procps \
        iproute2 \
    && rm -rf /var/lib/apt/lists/*

ENV ROS_LOG_DIR=/tmp/ros_logs_stage17
SHELL ["/bin/bash", "-c"]
CMD ["bash"]
