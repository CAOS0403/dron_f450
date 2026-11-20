#!/bin/bash
# Espera a la Pixhawk por USB y reenvía MAVLink:
#   udp 127.0.0.1:14551   -> scripts locales (udpin:127.0.0.1:14551)
#   udp 192.168.137.1:14550 -> Mission Planner / QGC en el portátil (cable)
#   udpbcast 10.42.0.255:14550 -> Mission Planner / QGC conectado a la red Wi-Fi dron-pi
while true; do
  DEV=$(ls /dev/serial/by-id/* 2>/dev/null | grep -iE "ardupilot|px4|pixhawk|cubepilot|holybro|mro" | head -1)
  [ -z "$DEV" ] && DEV=$(ls /dev/ttyACM* 2>/dev/null | head -1)
  if [ -n "$DEV" ]; then
    echo "Pixhawk en $DEV"
    exec "$HOME/.local/bin/mavproxy.py" --master="$DEV" --baudrate 115200 \
      --out=udp:127.0.0.1:14551 --out=udp:192.168.137.1:14550 --out=udpbcast:10.42.0.255:14550 \
      --daemon --non-interactive --state-basedir="$HOME/mav/logs"
  fi
  sleep 2
done
