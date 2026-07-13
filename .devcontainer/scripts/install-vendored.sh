#!/usr/bin/env bash
set -euo pipefail
src="$1" prefix="$2" jobs="${3:-$(nproc)}"
export CMAKE_PREFIX_PATH="${prefix}:${CMAKE_PREFIX_PATH:-}"
build() {
  local name="$1" source="$2"; shift 2
  cmake -S "${source}" -B "/tmp/build/${name}" -GNinja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${prefix}" "$@"
  cmake --build "/tmp/build/${name}" --parallel "${jobs}"
  cmake --install "/tmp/build/${name}"
}
build tiny-viewer "${src}/ctraj/thirdparty/tiny-viewer" -DBUILD_EXAMPLES=OFF
build ctraj "${src}/ctraj"
build ufomap "${src}/ufomap/ufomap"
build veta "${src}/veta"
build opengv "${src}/opengv" -DBUILD_TESTS=OFF -DBUILD_PYTHON=OFF
