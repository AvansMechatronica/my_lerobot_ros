#!/usr/bin/env bash
# Start the ROS 2 Launch Control Panel.
set -e

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"

exec python3 "$WS/control_panel/launch_control_panel.py" "$@"
