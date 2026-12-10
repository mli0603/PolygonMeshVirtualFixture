# Docker replication of "Anatomical Mesh-Based Virtual Fixtures for Surgical Robots"
# (Li et al., IROS 2020) -- https://github.com/mli0603/PolygonMeshVirtualFixture
#
# ROS 1 Noetic + cisst/SAW + dVRK 2.2.1 (pinned, see docker/dvrk_mesh_vf.repos),
# OpenIGTLink 3.0 built from source; builds the catkin package dvrk_mesh_vf
# (libdvrk_mesh_vf + simpleTeleop) and a headless benchmark (docker/bench).
#
# Build:
#   docker build --progress=plain -t osrr/mli0603__polygonmeshvirtualfixture:demo .
# Run the headless demo (CPU only, self-terminating, prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 --name osrr_meshvf -e ROS_DOMAIN_ID=300 \
#       osrr/mli0603__polygonmeshvirtualfixture:demo
# Individual parts: docker/run_demo.bash {bench|teleop|dvrk|all} (default all)
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git gfortran swig libxml2-dev libraw1394-dev libncurses5-dev \
      libcppunit-dev libqt5xmlpatterns5-dev qtbase5-dev libqt5opengl5-dev libbluetooth-dev \
      libjsoncpp-dev sox espeak libhidapi-dev libusb-1.0-0-dev libglib2.0-dev pkg-config \
      python3-catkin-tools python3-vcstool python3-osrf-pycommon python3-numpy python3-pip \
      ros-noetic-geometry-msgs ros-noetic-sensor-msgs ros-noetic-std-msgs ros-noetic-tf2-ros \
      ros-noetic-tf2-msgs ros-noetic-diagnostic-msgs ros-noetic-cv-bridge ros-noetic-image-transport \
      ros-noetic-robot-state-publisher ros-noetic-joint-state-publisher ros-noetic-xacro \
      ros-noetic-tf-conversions ros-noetic-kdl-parser \
    && rm -rf /var/lib/apt/lists/*

# OpenIGTLink 3.1 (README: "build and make install"), used by sawOpenIGTLink / dvrk_mesh_vf
# (master of 2020-09-25 = 3.1; the v3.0 tag ships no version file and find_package(OpenIGTLink 3) rejects it)
RUN git init -q /opt/OpenIGTLink-src && cd /opt/OpenIGTLink-src \
    && git fetch -q --depth 1 https://github.com/openigtlink/OpenIGTLink.git a575af050da89d12bd455eaf1b69386092f2b8af \
    && git checkout -q FETCH_HEAD \
    && cmake -S /opt/OpenIGTLink-src -B /opt/OpenIGTLink-build -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF \
         -DBUILD_SHARED_LIBS=ON -DCMAKE_BUILD_TYPE=Release \
         -DOpenIGTLink_INSTALL_PACKAGE_DIR=lib/cmake/OpenIGTLink \
    && make -C /opt/OpenIGTLink-build -j3 install \
    && echo /usr/local/lib/igtl > /etc/ld.so.conf.d/igtl.conf && ldconfig && rm -rf /opt/OpenIGTLink-build

# OpenIGTLink client used by docker/simple_teleop_probe.py in place of 3D Slicer
RUN pip3 install --no-cache-dir pyigtl==0.3.4 crcmod==1.7

# cisst / SAW / dVRK sources (pinned)
WORKDIR /ws
COPY docker/dvrk_mesh_vf.repos /ws/dvrk_mesh_vf.repos
RUN mkdir -p src && vcs import --recursive --shallow src < dvrk_mesh_vf.repos \
    || vcs import --recursive src < dvrk_mesh_vf.repos
# packages not needed headless
RUN for p in dvrk-ros/dvrk_video dvrk-ros/dvrk_hrsv_widget dvrk-ros/dvrk_matlab \
             cisst-saw/sawConstraintController/examples; do \
      [ -d src/$p ] && touch src/$p/CATKIN_IGNORE || true; done

RUN . /opt/ros/noetic/setup.sh && catkin init && \
    catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    catkin build -j3 --no-status --summarize saw_intuitive_research_kit saw_constraint_controller \
        saw_open_igt_link cisst_ros_bridge cisst_ros_crtk dvrk_robot

# the paper's code
COPY . /ws/src/dvrk_mesh_vf
RUN rm -rf /ws/src/dvrk_mesh_vf/.git && . /opt/ros/noetic/setup.sh && \
    catkin build -j3 --no-status --summarize dvrk_mesh_vf

# headless benchmark (links against the same cisstMesh / sawConstraintController code)
RUN . /opt/ros/noetic/setup.sh && . /ws/devel/setup.sh && \
    mkdir -p /ws/bench_build && cd /ws/bench_build && \
    cmake /ws/src/dvrk_mesh_vf/docker/bench -DCMAKE_BUILD_TYPE=Release \
      -Dcisst_DIR=/ws/devel/cmake \
      -DsawConstraintController_DIR=/ws/devel/share/sawConstraintController/cmake \
    && make -j3

ENV ROS_MASTER_URI=http://localhost:11600 QT_QPA_PLATFORM=offscreen
CMD ["bash", "/ws/src/dvrk_mesh_vf/docker/run_demo.bash", "all"]
