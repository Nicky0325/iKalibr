# iKalibr development container

Open this repository in VS Code and run **Dev Containers: Rebuild and Reopen in
Container**. The image is pinned to the inspected official iKalibr image digest;
it does not fetch source code or require GitHub SSH credentials. CTraj, Veta,
OpenGV, UFOMap, and their nested dependencies are built from this fork.

The container does not compile automatically when it opens. Build everything
with the default VS Code build task (`Ctrl+Shift+B`) or:

```bash
.devcontainer/scripts/build-workspace.sh 4
source /workspaces/ikalibr_ws/devel/setup.bash
```

The first build compiles the vendored dependencies and iKalibr. Later builds are
incremental. Build products remain in the bind-mounted workspace.

X11 is forwarded from a native Linux host. Before opening a GUI, permit the
container user to connect if your X server requires it:

```bash
xhost +local:docker
```

GPU execution is not enabled by this CPU container. The official base image's
COLMAP and GLOMAP commands are available for SfM workflows.
