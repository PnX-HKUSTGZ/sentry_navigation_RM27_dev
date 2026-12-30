#!/usr/bin/env bash
# Both entry points ship the same navigation and manual survey code.
set -euo pipefail
exec bash "$(dirname "$(readlink -f "$0")")/slam/package_slam.sh"
