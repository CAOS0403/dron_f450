#!/bin/bash
# MAVProxy con la Pixhawk por UART: TELEM2 -> /dev/ttyAMA0 (GPIO14/15, pines 8 y 10) a 921600
# (SERIAL2_BAUD = 921). El USB de la Pixhawk queda solo para configurarla desde la laptop.
# Reenvia MAVLink a:
#   udp 127.0.0.1:14551   -> fc.py / precland.py
#   udp 127.0.0.1:14552   -> scripts de Alberto (aterrizaje_real.py, prueba_camara.py)
#   udp 127.0.0.1:14553   -> grabador_vuelo
#   udp 192.168.137.1:14550 -> Mission Planner / QGC en el portatil (cable)
#   udpbcast 10.42.0.255:14550 -> Mission Planner / QGC por la red Wi-Fi dron-pi
# Version anterior (USB): mavproxy_start.sh.bak_antes_uart
exec "$HOME/.local/bin/mavproxy.py" --master=/dev/ttyAMA0 --baudrate 921600 \
  --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14553 --out=udp:192.168.137.1:14550 --out=udpbcast:10.42.0.255:14550 \
  --daemon --non-interactive --state-basedir="$HOME/mav/logs"
