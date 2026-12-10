#!/usr/bin/env bash
# run_with_twin.sh - twin preset: runs go2_gesture.py against the MuJoCo digital twin
# (unitree-go2air-digital-twin) instead of the real dog. The script itself is unchanged.
#
# Usage:  ./run_with_twin.sh                       (start the twin first: mjpython go2_twin.py)
#         PYTHON=~/.venvs/go2/bin/python ./run_with_twin.sh
#         TWIN_DIR=/path/to/unitree-go2air-digital-twin ./run_with_twin.sh
# Master values (environment): TWIN_DIR (default: ../unitree-go2air-digital-twin next to this repo),
#                              PYTHON (default: python3).
#
# Author: Emma L. D. Lieker, 2026-12-09, Version 1.0.0
HERE="$(cd "$(dirname "$0")" && pwd)"
TWIN_DIR="${TWIN_DIR:-$HERE/../unitree-go2air-digital-twin}"
if [ ! -f "$TWIN_DIR/run_with_twin.sh" ]; then
    echo "Digital twin not found at $TWIN_DIR (set TWIN_DIR)."; exit 1
fi
exec bash "$TWIN_DIR/run_with_twin.sh" "$HERE/go2_gesture.py" "$@"
