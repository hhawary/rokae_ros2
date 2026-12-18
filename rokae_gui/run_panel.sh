#!/bin/bash
# Start the control panel with the ROS 2 environment (used by the launcher entry).
for f in /opt/ros/humble/setup.bash /opt/ros/jazzy/setup.bash; do
    if [ -f "$f" ]; then . "$f"; break; fi
done
for f in "$HOME"/*/install/setup.bash "$HOME"/workspace/*/install/setup.bash; do
    [ -f "$f" ] && . "$f"
done 2>/dev/null
exec python3 "$(dirname "$(readlink -f "$0")")/rokae_control_gui.py" "$@"
