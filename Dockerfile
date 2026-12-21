# RIPNEON (Dong et al., "RIPNEON: Memory-Lite and Computation-Efficient Occupancy Mapping via Block
# Read-Write and Key Grids Expansion", ICRA 2026) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t osrr/nku-mobfly-robotics__ripneon:demo .
#
# Data:    the authors' KITTI odometry sequence 04 bag (kitti_04.zip, 402 MB, Google Drive id
#          19DhuliLytyWE1muJtT8tGTMrPKFXkaYb, linked from the README), unzipped so that <data>/kitti_04.bag
#          exists. docker/fetch_data.sh downloads and unzips it on the host.
#
# Demo:    plays the bag (simulated clock, default 0.5x) into the upstream pbmap_test node with the upstream
#          pbmap_kitti04.yaml parameters (RViz and visualization markers off), twice: with the upstream local
#          working set (17x17x5 blocks) and with a 33x33x5 one. Reports per-scan update time, the map memory the
#          node itself reports, the process peak RSS, the number of block reloads and of block files swapped to
#          disk, and the voxel-class agreement of the two maps saved on disk; ends with "[demo] RESULT: PASS|FAIL".
#          docker run --rm -v <data>:/data:ro osrr/nku-mobfly-robotics__ripneon:demo
#          docker run --rm -v <data>:/data:ro -v <out>:/out -e RIPNEON_OUT=/out \
#              osrr/nku-mobfly-robotics__ripneon:demo
#          env: RIPNEON_BAG (default /data/kitti_04.bag), RATE (bag playback rate, default 0.5),
#               RIPNEON_OUT (results dir, default a fresh temporary dir), ROS_DOMAIN_ID is unused (ROS 1).
#
# The upstream launch files start RViz and write to /home/charliedog/...; docker/run_demo.sh loads the same YAML
# and overrides only PointBlock/Path, Computation/dir, the visualization switches and (second run) the local
# block counts.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403 Forbidden: switch to packages.ros.org with the
# current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates git \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        libeigen3-dev ros-noetic-cv-bridge ros-noetic-pcl-conversions ros-noetic-pcl-ros ros-noetic-tf \
        ros-noetic-tf2-ros ros-noetic-visualization-msgs python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# catkin_simple, pinned to its current (2019) master commit.
RUN git clone https://github.com/catkin/catkin_simple.git /catkin_ws/src/catkin_simple \
    && git -C /catkin_ws/src/catkin_simple checkout 0e62848b12da76c8cc58a1add42b4f894d1ac21e

COPY . /catkin_ws/src/ripneon
RUN chmod +x /catkin_ws/src/ripneon/docker/*.sh /catkin_ws/src/ripneon/docker/*.py \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

RUN useradd -m -u 1000 ripneon
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER ripneon
WORKDIR /home/ripneon
CMD ["/catkin_ws/src/ripneon/docker/run_demo.sh"]
