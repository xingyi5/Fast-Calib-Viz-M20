FROM ros:noetic-ros-base AS builder

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        python3-catkin-tools \
        ros-noetic-pcl-ros \
        ros-noetic-pcl-conversions \
        ros-noetic-cv-bridge \
        ros-noetic-image-geometry \
        ros-noetic-rosbag \
        ros-noetic-tf \
        libopencv-contrib-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/ws
COPY CMakeLists.txt package.xml src/fast_calib/
COPY src/ src/fast_calib/src/
COPY include/ src/fast_calib/include/
COPY tests/ src/fast_calib/tests/
RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release

FROM ros:noetic-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-pcl-ros \
        ros-noetic-pcl-conversions \
        ros-noetic-cv-bridge \
        ros-noetic-image-geometry \
        ros-noetic-rosbag \
        ros-noetic-tf \
        libopencv-contrib-dev \
        python3-numpy \
        python3-yaml \
        python3-opencv \
    && rm -rf /var/lib/apt/lists/*

COPY --from=builder /opt/ws/devel /opt/ws/devel
WORKDIR /opt/ws/src/fast_calib
COPY package.xml ./
COPY launch/ launch/
COPY config/ config/
COPY rviz_cfg/ rviz_cfg/
RUN ln -s /output output && ln -s /data calib_data

CMD ["sleep", "infinity"]
