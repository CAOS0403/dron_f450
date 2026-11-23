# Dron F450 – aterrizaje de precisión (laptop)

- `docs/` – brief y resumen de control para la presentación.
- `f450_sim_panel/` – simulador SITL + panel web: `bash ~/dron_f450/f450_sim_panel/simular.sh`
  (usa `~/ardupilot` y `~/venv_sitl`, que se quedan en la carpeta personal).
- `f450_para_alberto/` – entregas para Alberto (reportes, parámetros, calibración, logs, zips)
  y `pruebas_wifi.sh` para las pruebas de banco por Wi-Fi.

En el Pi (`ssh pi` por cable, `ssh pi-wifi` por Wi-Fi) el código vive en
`~/aruco`, `~/mav`, `~/grabador_vuelo`, `~/dron_f450_sim`, `~/datos_alberto`, `~/calib_20261110`.
- `dron_real_prueba/` – OTRO control (el de la simulación, `aterrizaje_pd_ff.py`) adaptado al F450:
  `instalar_en_pi.sh` lo pone en `~/dron_real` del Pi y `~/dron_real/dron_real.sh` lo lanza. Ver `dron_real_prueba/LEEME_F450.md`.
- `simulacion/` – simulación en Gazebo de Alberto (rama `alberto/vuelo-real`, con historial): F450 sobre la plataforma oscilante,
  control `scripts/aterrizaje_pd_ff.py`, campañas y paquete para la Pi (`paquete_pi/`, `real/`). Ver `simulacion/README.md` y `simulacion/real/CAMBIOS_PARA_CARLOS.md`.
  Instalación en la PC: `bash ~/dron_f450/simulacion/install.sh`. En la Pi la carpeta se sigue llamando `~/dron_f450_sim`.

## Usar el repo en otra computadora

Los scripts asumen rutas fijas, así que conviene replicarlas:

1. **Clonar en `~/dron_f450`** (los scripts usan `~/dron_f450/...`):
   `git clone https://github.com/CAOS0403/dron_f450.git ~/dron_f450`
2. **ArduPilot SITL 4.7.1 en `~/ardupilot`** (solo para `f450_sim_panel/simular.sh`):
   ```
   git clone --recurse-submodules -b Copter-4.7.1 https://github.com/ArduPilot/ardupilot.git ~/ardupilot
   cd ~/ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y && ./waf configure --board sitl && ./waf copter
   ```
3. **Entorno Python `~/venv_sitl`**:
   `python3 -m venv ~/venv_sitl && ~/venv_sitl/bin/pip install pymavlink MAVProxy flask numpy opencv-python matplotlib pandas scipy`
4. **Acceso al Pi** (usuario `drones`): añadir a `~/.ssh/config`
   ```
   Host pi
       HostName 192.168.137.242
       User drones
   Host pi-wifi
       HostName 10.42.0.1
       User drones
   ```
   y pedir la contraseña / copiar tu llave con `ssh-copy-id pi`.

No se suben a git:
`__pycache__/` y `f450_sim_panel/sitl_run/` (se regenera al simular).

- `notas_claude/` – notas que Claude Code guardó sobre el proyecto (modo osc, control de la simulación en el dron real).
- `traer_codigo_pi.sh` – copia el código y la calibración del Pi (`~/aruco`, `~/mav`, …) a `pi_respaldo/` para subirlos.
- `pi_respaldo/` – copia del código del Pi (`aruco`, `mav`, `grabador_vuelo`, `dron_f450_sim`, `datos_alberto`, `calib_20261110`) del 2026-11-20.
  Las 94 sesiones del grabador van comprimidas en `pi_respaldo/grabador_vuelo/datos_comprimidos/` (una por archivo); para abrir una:
  `tar --zstd -xf sesion_048.tar.zst` (crea `sesion_048/`).
