FROM ulong2/ie_kalibr_image@sha256:2de8ac994a86951b6255e4b8485eae9982ea3ed03bac33dd9d0ee254e383587c

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=${USER_UID}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN if getent group "${USER_GID}" >/dev/null; then \
         EXISTING_GROUP="$(getent group "${USER_GID}" | cut -d: -f1)"; \
         useradd --uid "${USER_UID}" --gid "${EXISTING_GROUP}" --create-home --shell /bin/bash "${USERNAME}"; \
       else \
         groupadd --gid "${USER_GID}" "${USERNAME}"; \
         useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home --shell /bin/bash "${USERNAME}"; \
       fi \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
    && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
    && printf '\nsource /opt/ros/noetic/setup.bash\n[ -f /workspaces/ikalibr_ws/devel/setup.bash ] && source /workspaces/ikalibr_ws/devel/setup.bash\n' >> "/home/${USERNAME}/.bashrc"

ENV XDG_RUNTIME_DIR=/tmp/ikalibr-runtime
ENV QT_X11_NO_MITSHM=1

RUN mkdir -p "${XDG_RUNTIME_DIR}" && chmod 1777 "${XDG_RUNTIME_DIR}"

USER ${USERNAME}
WORKDIR /workspaces/ikalibr_ws/src/ikalibr
CMD ["sleep", "infinity"]
