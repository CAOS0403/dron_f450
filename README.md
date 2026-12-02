# Dron F450: aterrizaje de precisión con cámara sobre una plataforma oscilante

Un F450 (Pixhawk 1 con ArduCopter 4.7.1 + Raspberry Pi 5 con cámara OV9281) aterriza, sin GPS, sobre una plataforma
con oleaje, guiado por un pad de marcadores ArUco. La Pi detecta el pad, estima su movimiento y manda actitud y
empuje en GUIDED_NOGPS; la Pixhawk cierra el lazo interno. El piloto arma, despega y puede tomar el mando.

**Qué se usó, qué cambió y qué se dejó de usar:** [docs/HISTORIA_Y_ESTADO.md](docs/HISTORIA_Y_ESTADO.md).

## Por dónde empezar

| Busco… | Está en… |
|---|---|
| El control que voló del 23 al 24 nov | [dron_real_prueba/](dron_real_prueba/README.md): `pi/scripts/aterrizaje_tiempo_real.py` sobre `pi/scripts/aterrizaje_pd_ff.py` |
| Cómo se lanza en el dron | [dron_real_prueba/pi/dron_real.sh](dron_real_prueba/pi/dron_real.sh) (`volar-rt`) y [LEEME_F450.md](dron_real_prueba/LEEME_F450.md) |
| El código de la plataforma | [plataforma_arduino/](plataforma_arduino/LEEME.md) |
| La simulación en Gazebo | [simulacion/](simulacion/README.md) |
| Datos y análisis de los vuelos | carpetas `vuelos_*` (tabla de abajo) |
| Gráficas y animaciones para el reporte | [vuelos_20261128_vicon/](vuelos_20261128_vicon/LEEME.md) |
| El primer control (`aterrizar.py`) | [codigo_pi/](codigo_pi/) |

## Secciones

**Estado:** *Activo* = parte del sistema final. *Datos* = registros de vuelo. *Histórico* = se conserva como
evidencia y no se ejecuta en el dron actual. *Apoyo* = herramientas, notas y documentos.

| Carpeta o archivo | Estado | Qué es |
|---|---|---|
| `dron_real_prueba/` | Activo | Paquete del dron. `pi/`: lo que corre en la Raspberry Pi (`scripts/` control y visión, `real/` lanzador, cámara, detector con anillo y configuración). `pc/`: análisis. `pixhawk/`: failsafe que no quedó activo |
| `plataforma_arduino/` | Activo | Firmware de la plataforma: `original/`, `_max`, `_barrido` y `_azar` (el último cargado) |
| `simulacion/` | Activo | Gazebo + SITL: control, modelos, campañas y resultados |
| `arucos_anillo_30mm_ID10-17.pdf` | Activo | Anillo de marcadores para imprimir |
| `vuelos_*` | Datos | Un directorio por tanda de vuelos |
| `codigo_pi/` | Histórico | Primer control, `aterrizar.py`, y sus versiones. Dejó de usarse tras el 20 nov |
| `pi_respaldo/` | Histórico | Copia de la Pi del 20 nov (código, calibración y 94 sesiones del grabador) |
| `f450_para_alberto/` | Histórico | Entregas 1 a 4 para la simulación: reportes, parámetros, mediciones, logs |
| `aportacion_reporte_SO2/` | Histórico | Paquete de control (SO2) para el reporte, con datos hasta el 13 nov |
| `f450_sim_panel/` | Apoyo | SITL sin GPS + panel web. Aparte de la simulación de Gazebo |
| `docs/` | Apoyo | Esta guía y documentos de presentación (los previos no mencionan el control final) |
| `notas_claude/`, `prompts_agentes/` | Apoyo | Notas del proyecto y encargos que originaron el control en tiempo real y el oleaje |
| `traer_codigo_pi.sh`, `traer_ultimos_vuelos.sh` | Apoyo | Bajan código y vuelos de la Pi |
| `dron_real_prueba.zip`, `aportacion_reporte_SO2.zip` | Histórico | Copias comprimidas de sus carpetas en la fecha de entrega |

### Vuelos

| Carpeta | Control | Qué aporta |
|---|---|---|
| [vuelos_20261120_1610](vuelos_20261120_1610/analisis/ANALISIS.md) | `aterrizar.py` (inferido por los comandos) | Un aterrizaje y un accidente: oscilación de ±10° y apagado de la Pi |
| [vuelos_20261123_sesion108](vuelos_20261123_sesion108/analisis/ANALISIS.md) | `dron_real`, sincronía por fase | Estable; la Pi se apagó antes de descender |
| [vuelos_20261123_sesion116_119](vuelos_20261123_sesion116_119/analisis/ANALISIS.md) | `dron_real`, fase, sin anillo | 2 aterrizajes; la sincronía por fase no actuó |
| [vuelos_20261123_sesion120_132](vuelos_20261123_sesion120_132/analisis/ANALISIS.md) | tiempo real + anillo | Primeros vuelos en tiempo real |
| [vuelos_20261124_sesion133_136](vuelos_20261124_sesion133_136/analisis/ANALISIS.md) | igual que 120–132 | Más datos del mismo control |
| [vuelos_20261124_sesion137_147](vuelos_20261124_sesion137_147/analisis/ANALISIS.md) | tiempo real con ajustes del 23 nov | Toques más suaves y desarme automático |
| [vuelos_20261128_vicon](vuelos_20261128_vicon/LEEME.md) | versión no registrada | 5 vuelos medidos con Vicon |

Antes de citar resultados, ver [las contradicciones abiertas](docs/HISTORIA_Y_ESTADO.md#contradicciones-abiertas).

## Código duplicado a propósito

- `dron_real_prueba/pi/` y `simulacion/` comparten archivos que deben seguir **idénticos** (control, visión y detector).
- Los 12 archivos de `dron_real_prueba/pi/VERSION.txt` no se editan; los cambios van en capas aparte.
- No renombrar carpetas sin revisar las rutas: los scripts usan `~/dron_f450/...` y la rama `alberto/campana-b5v2` lee `vuelos_*` por nombre.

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

## Qué no se sube a git

`__pycache__/`, `f450_sim_panel/sitl_run/` (se regenera), las sesiones sin comprimir del grabador y lo que excluye
`simulacion/.gitignore` (por ejemplo `logs_*/`). Para abrir una sesión de `pi_respaldo/grabador_vuelo/datos_comprimidos/`:
`tar --zstd -xf sesion_048.tar.zst`.

En la Pi el código vive en `~/dron_real` (control actual), `~/mav` y `~/aruco` (control anterior), `~/grabador_vuelo`,
`~/dron_f450_sim`, `~/datos_alberto` y `~/calib_20261110`.
