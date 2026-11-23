#!/usr/bin/env bash
# Instala la simulacion del F450 (carpeta simulacion/ del repositorio dron_f450) en Ubuntu 22.04 + Gazebo Harmonic.
# Uso:  bash ~/dron_f450/simulacion/install.sh
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Paquete en: $DIR"

echo "== Dependencias de Python (enlaces de Gazebo + OpenCV) =="
sudo apt-get update
sudo apt-get install -y python3-gz-transport13 python3-gz-msgs10 python3-numpy python3-opencv python3-pip python3-matplotlib

# OpenCV fijo en la version con la que se obtuvieron los resultados (opencv-python 5.0.0.93, con aruco).
# Va en el sitio de usuario y tapa al python3-opencv 4.5 de apt. Exige numpy >= 2, con el que la
# scipy 1.8 de apt ya no importa scipy.signal: por eso se instalan aqui scipy y pandas compatibles
# (los usa tools/analizar_vuelo_f450.py). python-dateutil < 3 para no cambiarle la version a matplotlib.
echo "== OpenCV 5.0.0.93, numpy 2.2.6, scipy y pandas (usuario) =="
/usr/bin/python3 -m pip install --user "opencv-python==5.0.0.93" "numpy==2.2.6" \
    "scipy>=1.13" pandas "python-dateutil<3"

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
/usr/bin/python3 -c "import scipy, pandas; from scipy.signal import welch; print('scipy', scipy.__version__, 'y pandas', pandas.__version__, ': OK')"
/usr/bin/python3 -c "import pymavlink; print('pymavlink: OK')"
/usr/bin/python3 -c "import sys; sys.path.insert(0, '$DIR/scripts'); import aterrizaje_pd_ff; print('aterrizaje_pd_ff: OK')"
echo
echo "Listo. Abre una terminal NUEVA (o ejecuta: source ~/.bashrc) y sigue el README."
