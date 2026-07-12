#!/bin/sh
set -eu

install -d -m 0750 /var/lib/unitree-agent
install -o root -g root -m 0750 jetson/systemd/unitree-safe-poweroff /usr/local/sbin/unitree-safe-poweroff
install -o root -g root -m 0440 jetson/systemd/unitree-safe-poweroff.sudoers /etc/sudoers.d/unitree-safe-poweroff
echo "Install jetson/b2_app_listener.cpp and jetson/config/b2_app_listener.yaml in the existing ROS2 workspace before starting the container."
