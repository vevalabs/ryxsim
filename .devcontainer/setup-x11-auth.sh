#!/usr/bin/env bash
set -uo pipefail

dir="${XDG_RUNTIME_DIR:-/tmp}/ryxsim-x11"
file="$dir/Xauthority"
mkdir -p "$dir"
chmod 700 "$dir"
touch "$file"
chmod 600 "$file"

[ -n "${DISPLAY:-}" ] && command -v xauth >/dev/null || exit 0

# Host cookies are bound to the host name (FamilyLocal). Rewrite the family to FamilyWild
# (ffff) so the cookie matches whatever host name the container reports.
xauth nlist "$DISPLAY" | sed -e 's/^..../ffff/' | xauth -f "$file" nmerge - || true
