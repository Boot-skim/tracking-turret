#!/bin/bash
# Turret Eye: camera -> Hailo person detection -> pan/tilt tracking window
export XDG_RUNTIME_DIR=/run/user/$(id -u)
export WAYLAND_DISPLAY=wayland-0
export DISPLAY=:0
cd ~/hailo-rpi5-examples
source setup_env.sh >/dev/null
exec python -u ~/turret_tracker.py --model person \
    --pan-sign 1 --tilt-sign 1 --no-explore "$@"
