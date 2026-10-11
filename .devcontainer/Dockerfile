# Development image on the PyPA manylinux_2_34 baseline (AlmaLinux 9, glibc 2.34), so what is built and
# tested here runs on any manylinux_2_34 system. Conda (Miniforge) provides the ryxsim environment and
# PyChrono; the system packages are only the OpenGL / Vulkan stack the Chrono viewers load.
FROM quay.io/pypa/manylinux_2_34_x86_64

ARG USERNAME=vscode
ARG USER_UID=1000
ARG USER_GID=1000

RUN dnf install -y \
        sudo curl tar which procps-ng git \
        mesa-dri-drivers mesa-libGL mesa-libGLU mesa-libEGL mesa-vulkan-drivers vulkan-loader vulkan-tools \
        glx-utils libXrender libXext libXi libXrandr libXcursor libXinerama libxkbcommon-x11 \
    && dnf clean all

# non-root user with password-less sudo, as devcontainers expect
RUN groupadd --gid "$USER_GID" "$USERNAME" \
    && useradd --uid "$USER_UID" --gid "$USER_GID" --create-home --shell /bin/bash "$USERNAME" \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/$USERNAME" \
    && chmod 0440 "/etc/sudoers.d/$USERNAME"

# Miniforge in /opt/conda (conda-forge by default), owned by the user so it can create environments
RUN curl -fsSL -o /tmp/miniforge.sh \
        https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh \
    && bash /tmp/miniforge.sh -b -p /opt/conda \
    && rm /tmp/miniforge.sh \
    && /opt/conda/bin/conda clean -afy \
    && chown -R "$USER_UID:$USER_GID" /opt/conda
ENV PATH=/opt/conda/bin:$PATH
ENV PIP_BREAK_SYSTEM_PACKAGES=1

USER $USERNAME
RUN /opt/conda/bin/conda init bash
