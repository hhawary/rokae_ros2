#!/bin/bash
# Source ROS and, if PEER_IP is set, write a unicast discovery profile for the other machine.
set -e
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
if [ -n "$PEER_IP" ]; then
    ros2 run rokae_isaac_sim make_fastdds_profile.sh "$PEER_IP" /tmp/fastdds_peers.xml >/dev/null
    export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_peers.xml
fi
exec "$@"
