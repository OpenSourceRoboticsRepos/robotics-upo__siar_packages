# SIAR sewer-robot ROS packages (robotics-upo/siar_packages, branch kinetic) +
# the IROS 2017 localization stack "RGBD-based Robot Localization in Sewer
# Networks" (amcl_sewer, sewer_graph, simple_graph, functions, manhole_detector),
# which upstream only keeps in the *master* branch (localization_siar/, commit
# 741c98f) and is fetched here at build time. ROS Kinetic / Ubuntu 16.04, CPU only.
#
# Build:
#   docker build --progress=plain -t osrr/robotics-upo__siar_packages:demo .
#
# Demo (headless, self-terminating; replays Experiment 1 of the paper on a small
# subset of the 12.6 GB public bag that docker/fetch_bag_subset.py extracts with
# HTTP range requests: wheel /odom + /up camera image headers, ~20 MB):
#   mkdir -p /tmp/siar_data
#   python3 docker/fetch_bag_subset.py \
#     https://robotics.upo.es/~daletei/SIAR/Dataset/2017-01-17_sewers_jan/siar_2017-01-17-10-25-40.bag \
#     /tmp/siar_data/exp1.pkl 945 1e9 5
#   docker run --rm --name osrr_siar -e ROS_MASTER_URI=http://localhost:11470 \
#     -v /tmp/siar_data:/data osrr/robotics-upo__siar_packages:demo
#   (env: RATE=4 playback rate, DURATION=<s> to replay only the first part)
#   Prints per-manhole localization errors and "[demo] RESULT: PASS|FAIL".
#
# Other entry points:
#   docker run --rm osrr/robotics-upo__siar_packages:demo /ws/devel/lib/sewer_graph/test_sewer_graph   (graph loader test)
#   docker run --rm osrr/robotics-upo__siar_packages:demo bash -lc 'rospack list | grep siar'
FROM ros:kinetic-ros-base-xenial

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# Kinetic is EOL: the ROS apt key shipped in the image has expired; refresh it.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
 && (apt-key del 421C365BD9FF1F717815A3895523BAEEB01FA116 >/dev/null 2>&1 || true) \
 && (apt-get update || true) \
 && apt-get install -y --no-install-recommends curl ca-certificates gnupg \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
 && echo "deb http://packages.ros.org/ros/ubuntu xenial main" > /etc/apt/sources.list.d/ros1.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake git libkml-dev libgsl-dev libboost-all-dev \
      ros-kinetic-tf ros-kinetic-nav-msgs ros-kinetic-visualization-msgs \
      ros-kinetic-pcl-ros ros-kinetic-pcl-conversions ros-kinetic-octomap-ros \
      ros-kinetic-cv-bridge ros-kinetic-image-transport ros-kinetic-cmake-modules \
      ros-kinetic-compressed-depth-image-transport ros-kinetic-dynamic-reconfigure \
      ros-kinetic-kdl-parser ros-kinetic-robot-state-publisher ros-kinetic-actionlib \
      ros-kinetic-actionlib-msgs ros-kinetic-rosbag ros-kinetic-joy \
      python-numpy \
 && rm -rf /var/lib/apt/lists/*

# External dependencies (pinned): arduimu_v3 (siar_driver), libelium_waspmote_gas_node
# (udp_bridge), functions (siar_driver needs linear_interpolator.hpp; it is a superset of
# the older copy bundled in localization_siar/functions, which is dropped), all listed in
# the upstream README, and the
# localization_siar metapackage from the upstream master branch.
ARG SIAR_MASTER=741c98fd0fbec4e862c7f4794d7513d6100421b3
ARG ARDUIMU=1ebbb538897b
ARG LIBELIUM=a0b5992621d2
ARG FUNCTIONS=2cfcd720fc71
RUN mkdir -p /ws/src && cd /ws/src \
 && git clone -q https://github.com/robotics-upo/arduimu_v3.git && git -C arduimu_v3 checkout -q ${ARDUIMU} \
 && git clone -q https://github.com/robotics-upo/functions.git && git -C functions checkout -q ${FUNCTIONS} \
 && git clone -q https://github.com/robotics-upo/libelium_waspmote_gas_node.git && git -C libelium_waspmote_gas_node checkout -q ${LIBELIUM} \
 && curl -sSL https://codeload.github.com/robotics-upo/siar_packages/tar.gz/${SIAR_MASTER} \
    | tar xz --strip-components=1 siar_packages-${SIAR_MASTER}/localization_siar \
 && rm -f localization_siar/localization_siar/CMakeLists.txt~ \
 && rm -rf localization_siar/functions \
 && sed -i '1i #include <opencv2/imgcodecs.hpp>' localization_siar/manhole_detector/src/generate_dataset_learning.cpp
# ^ OpenCV 3 (Kinetic) moved cv::imdecode/IMREAD_* to imgcodecs (code was written for OpenCV 2.4)

COPY frame_dropper /ws/src/siar_packages/frame_dropper
COPY rssi_get      /ws/src/siar_packages/rssi_get
COPY siar_arm      /ws/src/siar_packages/siar_arm
COPY siar_driver   /ws/src/siar_packages/siar_driver
COPY siar_model    /ws/src/siar_packages/siar_model
COPY siar_packages /ws/src/siar_packages/siar_packages
COPY udp_bridge    /ws/src/siar_packages/udp_bridge
RUN source /opt/ros/kinetic/setup.bash && cd /ws \
 && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -n 40 \
 && test -x devel/lib/amcl_sewer/amcl_node && test -x devel/lib/siar_driver/siar_node

COPY docker /ws/src/siar_packages/docker
RUN echo "source /ws/devel/setup.bash" >> /root/.bashrc
ENV ROS_MASTER_URI=http://localhost:11470
WORKDIR /ws
CMD ["bash", "/ws/src/siar_packages/docker/run_demo.sh"]
