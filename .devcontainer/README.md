# iKalibr development containers

These images build from pinned ROS Noetic or NVIDIA CUDA base images. They do not
use the author's `ulong2/ie_kalibr_image` image and do not require SSH keys.
CTraj, Veta, OpenGV, UFOMap, and tiny-viewer are copied from this repository and
compiled into `/opt/ikalibr-deps` while the image is built.

The default **Dev Containers: Rebuild and Reopen in Container** command builds
the CPU image with COLMAP 4.0.4. Reopening does not rebuild dependencies or the
workspace. Build iKalibr on demand with `Ctrl+Shift+B` or:

```bash
.devcontainer/scripts/build-workspace.sh 4
source /workspaces/ikalibr_ws/devel/setup.bash
```

## Image variants

```bash
.devcontainer/scripts/build-images.sh cpu --sfm-stack modern
.devcontainer/scripts/build-images.sh cpu --sfm-stack legacy
.devcontainer/scripts/build-images.sh cuda --sfm-stack modern
.devcontainer/scripts/build-images.sh verify-all --sfm-stack modern
```

Use `.devcontainer/cuda/devcontainer.json` as the VS Code configuration for
CUDA 12.4. The CUDA runtime requires NVIDIA Container Toolkit and a compatible
host driver. GPU execution cannot be verified on a host without NVIDIA hardware.

The modern stack installs COLMAP 4.0.4 and a `glomap mapper` compatibility shim
that invokes `colmap global_mapper`. The legacy selection builds GLOMAP 1.0.0
with its recursively pinned COLMAP/PoseLib sources.

X11 uses `/tmp/.X11-unix`. On hosts that restrict local clients, run:

```bash
xhost +local:docker
```
