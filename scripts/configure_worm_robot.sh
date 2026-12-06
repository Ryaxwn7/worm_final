#!/usr/bin/env bash
set -euo pipefail
worm_configure_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 "$worm_configure_root/scripts/configure_worm_robot.py" "$@"
