#!/usr/bin/env bash
# Make the host GPU usable by the container user. Idempotent; a no-op on hosts without a GPU.
set -euo pipefail

# GPU device nodes are owned by host groups (e.g. video/render) whose GIDs vary per host.
# Joining those groups only affects processes started afterwards, and the VS Code server (and
# every terminal it spawns) is often already running when this script executes. Instead, open
# up the nodes themselves: they live in the container's private /dev, which Docker recreates
# on each start (hence postStartCommand), so the host's permissions are untouched.
for dev in /dev/nvidia* /dev/dri/*; do
  [ -c "$dev" ] || continue
  sudo chmod a+rw "$dev"
done

# The NVIDIA container toolkit mounts driver libraries at host paths (e.g. /usr/lib64 on
# openSUSE/Fedora) that this image's dynamic loader may not search.
conf=/etc/ld.so.conf.d/zz-host-nvidia.conf
dirs="$(find /usr/lib /usr/lib64 /usr/local/lib -maxdepth 2 \
  \( -name 'libGLX_nvidia.so*' -o -name 'libnvidia-*.so*' -o -name 'libcuda.so*' \) \
  -printf '%h\n' 2>/dev/null | sort -u)"
if [ -n "$dirs" ]; then
  echo "$dirs" | sudo tee "$conf" >/dev/null
else
  sudo rm -f "$conf"
fi
sudo ldconfig
