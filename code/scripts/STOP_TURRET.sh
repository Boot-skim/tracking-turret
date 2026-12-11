#!/bin/bash
# STOP: close the tracker, then switch the laser off
pkill -f "turret_[t]racker.py" 2>/dev/null
pkill -f "turret_[g]st.py" 2>/dev/null
pkill -f "Hail[o] Simple" 2>/dev/null
sleep 1
python3 - <<'PY' 2>/dev/null
import serial, time
try:
    s = serial.Serial(
        "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        115200, timeout=0.5)
    time.sleep(2.2)
    s.write(b"L0\n")
    time.sleep(0.2)
    s.close()
except Exception:
    pass
PY
echo "tracker stopped"
