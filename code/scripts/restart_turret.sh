#!/bin/bash
# safe restart: free devices held by crashed instances, start fresh
for dev in /dev/video0 /dev/video4 /dev/hailo0 /dev/ttyUSB0; do
  for p in $(fuser "$dev" 2>/dev/null); do
    [ "$p" -gt 1000 ] 2>/dev/null && kill -9 "$p" 2>/dev/null
  done
done
pkill -f "turret_[t]racker.py" 2>/dev/null
pkill -f "turret_[g]st.py" 2>/dev/null
pkill -f "Hail[o] Simple" 2>/dev/null
sleep 2
nohup ~/turret_window.sh > /tmp/turret_live.log 2>&1 &
sleep 1
echo "tracker started (pid $!) — log: /tmp/turret_live.log"
