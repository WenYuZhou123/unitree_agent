#!/bin/sh
set -eu
. /opt/ros/humble/setup.sh
exec python3 /opt/unitree-agent/unitree_robot_agent.py "$@"
