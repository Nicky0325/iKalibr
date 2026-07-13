#!/usr/bin/env bash
set -euo pipefail
user="$1" uid="$2" gid="$3"
if getent group "${gid}" >/dev/null; then
  group="$(getent group "${gid}" | cut -d: -f1)"
else
  groupadd --gid "${gid}" "${user}"
  group="${user}"
fi
useradd --uid "${uid}" --gid "${group}" --create-home --shell /bin/bash "${user}"
echo "${user} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${user}"
chmod 0440 "/etc/sudoers.d/${user}"
printf '\nsource /opt/ros/noetic/setup.bash\n[ -f /workspaces/ikalibr_ws/devel/setup.bash ] && source /workspaces/ikalibr_ws/devel/setup.bash\n' >> "/home/${user}/.bashrc"
mkdir -p /tmp/ikalibr-runtime
chmod 1777 /tmp/ikalibr-runtime
