#!/usr/bin/env bash
# Start LeLab (web UI) using the lerobot virtual environment.
set -e

VENV="${LEROBOT_VENV:-$HOME/lerobot/.venv}"

source /opt/ros/jazzy/setup.bash
source "$VENV/bin/activate"

exec lelab "$@"
