#!/usr/bin/env bash
set -euo pipefail
prefix="$1" jobs="${2:-$(nproc)}" cuda="${ENABLE_CUDA:-OFF}"
export CMAKE_PREFIX_PATH="${prefix}:${CMAKE_PREFIX_PATH:-}"
clone_build() {
  local name="$1" repo="$2" revision="$3"; shift 3
  git clone --filter=blob:none "${repo}" "/tmp/src/${name}"
  git -C "/tmp/src/${name}" checkout --detach "${revision}"
  cmake -S "/tmp/src/${name}" -B "/tmp/build/${name}" -GNinja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${prefix}" "$@"
  cmake --build "/tmp/build/${name}" --parallel "${jobs}"
  cmake --install "/tmp/build/${name}"
}
clone_build eigen https://gitlab.com/libeigen/eigen.git 3.4.0 \
  -DEIGEN_BUILD_DOC=OFF -DBUILD_TESTING=OFF
clone_build spdlog https://github.com/gabime/spdlog.git v1.15.3 \
  -DSPDLOG_BUILD_EXAMPLE=OFF -DSPDLOG_BUILD_TESTS=OFF -DSPDLOG_BUILD_BENCH=OFF
clone_build sophus https://github.com/strasdat/Sophus.git 1.22.10 \
  -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
clone_build magic-enum https://github.com/Neargye/magic_enum.git v0.9.6 \
  -DMAGIC_ENUM_OPT_BUILD_TESTS=OFF -DMAGIC_ENUM_OPT_BUILD_EXAMPLES=OFF
clone_build ceres https://github.com/ceres-solver/ceres-solver.git 2.2.0 \
  -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
  -DUSE_CUDA="${cuda}" -DCMAKE_CUDA_ARCHITECTURES=all-major
clone_build pangolin https://github.com/stevenlovegrove/Pangolin.git v0.8 \
  -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF
