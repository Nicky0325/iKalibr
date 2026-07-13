#!/usr/bin/env bash
set -euo pipefail
stack="$1" prefix="$2" jobs="${3:-$(nproc)}" cuda="${ENABLE_CUDA:-OFF}"
export CMAKE_PREFIX_PATH="${prefix}:${CMAKE_PREFIX_PATH:-}"
mkdir -p /tmp/src /tmp/build "${prefix}/bin"
if [[ "${stack}" == modern ]]; then
  git clone --filter=blob:none https://github.com/colmap/colmap.git /tmp/src/colmap
  git -C /tmp/src/colmap checkout --detach 4.0.4
  sed -i 's/find_package(Glog ${COLMAP_FIND_TYPE})//g' /tmp/src/colmap/cmake/FindDependencies.cmake
  sed -i 's/OIIO_MAKE_VERSION(3, 0, 0)/30000/g' /tmp/src/colmap/src/colmap/sensor/bitmap.cc
  sed -i 's/OIIO_MAKE_VERSION(2, 5, 3)/20503/g' /tmp/src/colmap/src/colmap/util/oiio_utils.cc
  cat > /tmp/src/colmap/cmake/FindOpenImageIO.cmake <<'CMAKE'
find_path(OpenImageIO_INCLUDE_DIR OpenImageIO/imageio.h)
find_library(OpenImageIO_LIBRARY NAMES OpenImageIO)
find_library(OpenImageIO_UTIL_LIBRARY NAMES OpenImageIO_Util)
include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(OpenImageIO REQUIRED_VARS OpenImageIO_INCLUDE_DIR OpenImageIO_LIBRARY)
if(OpenImageIO_FOUND AND NOT TARGET OpenImageIO::OpenImageIO)
  add_library(OpenImageIO::OpenImageIO UNKNOWN IMPORTED)
  set_target_properties(OpenImageIO::OpenImageIO PROPERTIES IMPORTED_LOCATION "${OpenImageIO_LIBRARY}" INTERFACE_INCLUDE_DIRECTORIES "${OpenImageIO_INCLUDE_DIR}" INTERFACE_LINK_LIBRARIES "${OpenImageIO_UTIL_LIBRARY}")
endif()
CMAKE
  cmake -S /tmp/src/colmap -B /tmp/build/colmap -GNinja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${prefix}" \
    -DGUI_ENABLED=ON -DOPENGL_ENABLED=ON -DCUDA_ENABLED="${cuda}" \
    -DONNX_ENABLED=OFF -DCMAKE_CUDA_ARCHITECTURES=all-major
  cmake --build /tmp/build/colmap --parallel "${jobs}"
  cmake --install /tmp/build/colmap
  cat > "${prefix}/bin/glomap" <<'SHIM'
#!/usr/bin/env bash
set -euo pipefail
[[ "${1:-}" == mapper ]] || { echo "usage: glomap mapper [options]" >&2; exit 2; }
shift
exec colmap global_mapper "$@"
SHIM
  chmod +x "${prefix}/bin/glomap"
elif [[ "${stack}" == legacy ]]; then
  git clone --branch 1.0.0 --recursive --depth 1 https://github.com/colmap/glomap.git /tmp/src/glomap
  cmake -S /tmp/src/glomap -B /tmp/build/glomap -GNinja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${prefix}" \
    -DCUDA_ENABLED="${cuda}" -DCMAKE_CUDA_ARCHITECTURES=all-major
  cmake --build /tmp/build/glomap --parallel "${jobs}"
  cmake --install /tmp/build/glomap
else
  echo "SFM_STACK must be modern or legacy" >&2
  exit 2
fi
PATH="${prefix}/bin:${PATH}" colmap help >/dev/null
PATH="${prefix}/bin:${PATH}" glomap mapper -h >/dev/null
