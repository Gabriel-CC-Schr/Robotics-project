FROM osrf/ros:jazzy-desktop-full

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-clearpath-simulator \
        ros-jazzy-clearpath-nav2-demos \
        ros-jazzy-pointcloud-to-laserscan \
        python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /root
