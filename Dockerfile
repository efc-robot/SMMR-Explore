# SMMR-Explore (Yu, Tong et al., ICRA 2021) on ROS 1 Melodic / Ubuntu 18.04, CPU only, headless.
#
# Build:   docker build -t smmr-explore:demo .
#
# Demo:    one simulated TurtleBot3 explores the authors' small Gazebo world with the MMPF explorer;
#          ends with "[demo] RESULT: PASS|FAIL" (PASS = the explorer reported the end of the exploration within
#          1500 simulated seconds). Takes 2-25 minutes. Runs differ: the robot can stand still for a long time, and
#          the end can be reported too early; look at the free area (about 261 m2 when complete).
#          docker run --rm --cpus=3 --memory=24g smmr-explore:demo
#          docker run --rm --cpus=3 -v <out>:/out -e SMMR_OUT=/out smmr-explore:demo \
#              /catkin_ws/src/docker/run_explore.py --env large --method rrt --limit 2100
#
# Options: --build-arg LIDAR_RANGE=5.5   lidar range of the authors' topoexplore branch (default: 3.5 m, installed package).
#              With it the robot explores much faster, also in the large world.
#          --build-arg APPLY_FIXES=1     docker/suggested_fixes.patch
#
# Comparison of MMPF and RRT (saved runs): docker/analyze_runs.py <out>
#
# The multi-robot part needs the authors' 2D PointNetVLAD weights (model_test.ckpt), which are not in the
# repository. Without them no robot finds the pose of another, so the demo is single-robot and leaves out the
# matching node (docker/single_robot_headless.launch).
FROM ros:melodic-perception-bionic

ARG JOBS=3

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403: use packages.ros.org with the current ROS key
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && chmod 644 /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ninja-build stow google-mock libcairo2-dev libgflags-dev libgoogle-glog-dev \
        liblua5.2-dev lua5.2 libprotobuf-dev protobuf-compiler libsuitesparse-dev libeigen3-dev \
        libboost-all-dev python-numpy \
        ros-melodic-tf2-eigen ros-melodic-urdf ros-melodic-robot-state-publisher ros-melodic-xacro \
        ros-melodic-gazebo-ros ros-melodic-gazebo-plugins \
        ros-melodic-move-base ros-melodic-teb-local-planner ros-melodic-bfl \
        ros-melodic-turtlebot3-description ros-melodic-turtlebot3-slam \
        ros-melodic-map-msgs ros-melodic-image-geometry ros-melodic-laser-geometry \
    && rm -rf /var/lib/apt/lists/*

# Modified Cartographer of the authors, with their Ceres copy and the Abseil commit of install_abseil.sh
RUN git clone https://github.com/efc-robot/Cartographer-for-SMMR.git /carto_ws/src \
    && git -C /carto_ws/src checkout d305245e500dc74a60bf10b0cd25a2683a5fff1a \
    && git clone https://github.com/abseil/abseil-cpp.git /opt/abseil-cpp \
    && git -C /opt/abseil-cpp checkout d902eb869bcfacc1bad14933ed9af4bed006d481

RUN mkdir -p /opt/abseil-cpp/build && cd /opt/abseil-cpp/build \
    && cmake .. -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
        -DCMAKE_INSTALL_PREFIX=/usr/local/stow/absl \
    && ninja -j${JOBS} install && cd /usr/local/stow && stow absl && rm -rf /opt/abseil-cpp

RUN mkdir -p /tmp/ceres && cd /tmp/ceres \
    && cmake /carto_ws/src/ceres-solver-master -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
    && make -j${JOBS} install && rm -rf /tmp/ceres

# (only the library and tools: the unit tests that a plain "ninja install" also builds are left out)
RUN mkdir -p /tmp/carto && cd /tmp/carto \
    && cmake /carto_ws/src/cartographer-master -G Ninja -DCMAKE_BUILD_TYPE=Release \
    && ninja -j${JOBS} cartographer cartographer_pbstream cartographer_print_configuration \
        cartographer_autogenerate_ground_truth cartographer_compute_relations_metrics \
    && cmake -P cmake_install.cmake && rm -rf /tmp/carto

RUN . /opt/ros/melodic/setup.sh && cd /carto_ws \
    && catkin_make_isolated --install --install-space /opt/carto_ros -j${JOBS} -DCMAKE_BUILD_TYPE=Release \
        --only-pkg-with-deps cartographer_ros --ignore-pkg cartographer ceres-solver cartographer_rviz \
    && rm -rf /carto_ws/build_isolated /carto_ws/devel_isolated

COPY src /catkin_ws/src
COPY docker/suggested_fixes.patch /tmp/suggested_fixes.patch
# the authors' code is built as released; --build-arg APPLY_FIXES=1 builds it with docker/suggested_fixes.patch
ARG APPLY_FIXES=0
RUN if [ "$APPLY_FIXES" = 1 ]; then patch -p1 -d /catkin_ws < /tmp/suggested_fixes.patch; fi
RUN . /opt/carto_ros/setup.sh && cd /catkin_ws \
    && catkin_make -j${JOBS} -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF

# range of the simulated lidar in metres; 3.5 is the value of the installed turtlebot3_description package
ARG LIDAR_RANGE=3.5
RUN sed -i "s|<max>3.5</max>|<max>${LIDAR_RANGE}</max>|" \
        /opt/ros/melodic/share/turtlebot3_description/urdf/turtlebot3_burger.gazebo.xacro \
    && grep -q "<max>${LIDAR_RANGE}</max>" /opt/ros/melodic/share/turtlebot3_description/urdf/turtlebot3_burger.gazebo.xacro

COPY docker /catkin_ws/src/docker
RUN chmod +x /catkin_ws/src/docker/*.py /catkin_ws/src/docker/*.sh && useradd -m -u 1000 smmr
ENV TURTLEBOT3_MODEL=burger ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER smmr
ENTRYPOINT ["/catkin_ws/src/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/docker/run_explore.py", "--env", "small", "--method", "mmpf"]
