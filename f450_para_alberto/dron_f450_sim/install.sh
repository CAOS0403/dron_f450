#!/usr/bin/env bash
# Instala el paquete dron_f450_sim en Ubuntu 22.04 + Gazebo Harmonic.
# Uso:  bash ~/dron_f450_sim/install.sh
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Paquete en: $DIR"

echo "== Dependencias de Python (enlaces de Gazebo + OpenCV) =="
sudo apt-get update
sudo apt-get install -y python3-gz-transport13 python3-gz-msgs10 python3-numpy python3-opencv python3-pip python3-matplotlib

if ! /usr/bin/python3 -c "import cv2; cv2.aruco.getPredefinedDictionary" 2>/dev/null; then
  echo "OpenCV del sistema sin modulo aruco -> instalando opencv-contrib-python (usuario)"
  /usr/bin/python3 -m pip install --user "opencv-contrib-python<4.11"
fi

if ! /usr/bin/python3 -c "import pymavlink" 2>/dev/null; then
  echo "pymavlink no encontrado -> instalando (usuario)"
  /usr/bin/python3 -m pip install --user pymavlink
fi

echo "== Ruta de recursos de Gazebo =="
LINE="export GZ_SIM_RESOURCE_PATH=$DIR/models:$DIR/worlds:\$GZ_SIM_RESOURCE_PATH"
if ! grep -qxF "$LINE" ~/.bashrc; then
  echo "$LINE" >> ~/.bashrc
  echo "Agregado a ~/.bashrc"
else
  echo "Ya estaba en ~/.bashrc"
fi

chmod +x "$DIR"/scripts/*.py "$DIR"/tools/*.py
mkdir -p "$DIR/logs"

echo "== Verificacion =="
/usr/bin/python3 -c "from gz.transport13 import Node; from gz.msgs10.double_pb2 import Double; print('gz-transport Python: OK')"
/usr/bin/python3 -c "import cv2; cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); print('OpenCV', cv2.__version__, 'con aruco: OK')"
/usr/bin/python3 -c "import pymavlink; print('pymavlink: OK')"
/usr/bin/python3 -c "import sys; sys.path.insert(0, '$DIR/scripts'); import aterrizaje_pd_ff; print('aterrizaje_pd_ff: OK')"
echo
echo "Listo. Abre una terminal NUEVA (o ejecuta: source ~/.bashrc) y sigue el README."
