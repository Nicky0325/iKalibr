# syntax=docker/dockerfile:1.7
ARG CPU_BASE=ros:noetic-ros-base-focal@sha256:72b8bc59035dc0a5b8e07aae28c16caa84192971d72d207c72ed734fb1d5e97d
ARG CUDA_BASE=nvidia/cuda:12.4.1-devel-ubuntu20.04@sha256:8d577fd078ae56c37493af4454a5b700c72a7f1aeb9ff3d0adc0459fc47752a4
ARG BASE_STAGE=cpu-system
FROM ${CPU_BASE} AS cpu-system

FROM ${CUDA_BASE} AS cuda-system
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ca-certificates curl gnupg2 \
 && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
 && echo 'deb http://packages.ros.org/ros/ubuntu focal main' > /etc/apt/sources.list.d/ros1.list \
 && apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ros-noetic-ros-base \
 && rm -rf /var/lib/apt/lists/*

FROM ${BASE_STAGE} AS deps-builder
ARG SFM_STACK=modern
ARG ENABLE_CUDA=OFF
ARG CMAKE_VERSION=3.30.1
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential ca-certificates curl git ninja-build pkg-config python3 python3-pip sudo gdb openssh-client mesa-utils \
    libboost-all-dev libcereal-dev libgoogle-glog-dev libgflags-dev libatlas-base-dev libsuitesparse-dev \
    libglew-dev libgl1-mesa-dev libglu1-mesa-dev libegl1-mesa-dev libwayland-dev libxkbcommon-dev \
    libx11-dev libxi-dev libxxf86vm-dev libxrandr-dev libjpeg-dev libpng-dev libtiff-dev \
    libopencv-dev libpcl-dev libyaml-cpp-dev libsqlite3-dev libmetis-dev libfreeimage-dev \
    libflann-dev liblz4-dev libcurl4-openssl-dev qtbase5-dev libqt5opengl5-dev libcgal-dev \
    libopenimageio-dev libopengl-dev \
    ros-noetic-catkin ros-noetic-cv-bridge ros-noetic-velodyne-msgs ros-noetic-velodyne-pointcloud \
 && rm -rf /var/lib/apt/lists/*
RUN arch="$(uname -m)" \
 && curl -fsSL "https://github.com/Kitware/CMake/releases/download/v${CMAKE_VERSION}/cmake-${CMAKE_VERSION}-linux-${arch}.tar.gz" \
 | tar -xz --strip-components=1 -C /usr/local
COPY .devcontainer/scripts/install-public-deps.sh /usr/local/bin/install-public-deps
RUN ENABLE_CUDA="${ENABLE_CUDA}" install-public-deps /opt/ikalibr-deps "$(nproc)"
COPY thirdparty /tmp/vendor
COPY .devcontainer/scripts/install-vendored.sh /usr/local/bin/install-vendored
RUN install-vendored /tmp/vendor /opt/ikalibr-deps "$(nproc)"
COPY .devcontainer/scripts/install-sfm.sh /usr/local/bin/install-sfm
RUN ENABLE_CUDA="${ENABLE_CUDA}" install-sfm "${SFM_STACK}" /opt/ikalibr-deps "$(nproc)" \
 && rm -rf /tmp/src /tmp/build /tmp/vendor

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=1000
RUN apt-get update && apt-get install -y --no-install-recommends ros-noetic-pcl-ros \
 && rm -rf /var/lib/apt/lists/*
COPY .devcontainer/scripts/container-setup.sh /usr/local/bin/container-setup
RUN container-setup "${USERNAME}" "${USER_UID}" "${USER_GID}"
ENV IKALIBR_THIRDPARTY_PREFIX=/opt/ikalibr-deps \
    CMAKE_PREFIX_PATH=/opt/ikalibr-deps \
    PATH=/opt/ikalibr-deps/bin:$PATH \
    LD_LIBRARY_PATH=/opt/ikalibr-deps/lib:/opt/ikalibr-deps/lib64 \
    QT_X11_NO_MITSHM=1 XDG_RUNTIME_DIR=/tmp/ikalibr-runtime
LABEL org.ikalibr.sfm-stack="${SFM_STACK}" \
      org.ikalibr.dependencies="Eigen-3.4.0,Ceres-2.2.0,Sophus-1.22.10,magic_enum-0.9.6,Pangolin-0.8,spdlog-1.15.3"
USER ${USERNAME}
WORKDIR /workspaces/ikalibr_ws/src/ikalibr
CMD ["sleep", "infinity"]

FROM deps-builder AS cpu-dev
FROM deps-builder AS cuda-dev

FROM cpu-dev AS cpu-verify
USER root
COPY . /workspaces/ikalibr_ws/src/ikalibr
RUN chown -R vscode /workspaces/ikalibr_ws
USER vscode
RUN .devcontainer/scripts/build-workspace.sh "$(nproc)"

FROM cuda-dev AS cuda-verify
USER root
COPY . /workspaces/ikalibr_ws/src/ikalibr
RUN chown -R vscode /workspaces/ikalibr_ws
USER vscode
RUN .devcontainer/scripts/build-workspace.sh "$(nproc)"
