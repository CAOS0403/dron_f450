# Paper: Predictive Touchdown Gating for Camera-Based Landing of a Low-Cost Multirotor on an Irregularly Oscillating Platform

Material del manuscrito enviado a *Drones* (MDPI).

| Carpeta | Contenido |
|---|---|
| `latex/` | `F450_paper_v2.tex` y `references_v2.bib`, la versión de Overleaf de esta revisión |
| `figuras/` | Figuras nuevas o rehechas en esta revisión (2, 3, 6, 7, 8, 9 y 10) |
| `scripts/` | Scripts que calculan los números y generan las figuras de esta revisión |

Los registros por ciclo de la campaña de ablación B6 (sesión `campana-b6-ventana-contacto`: CSV
`aterrizaje_20261201_*.csv` y consola de cada intento por brazo A/B/C, y logs de SITL, Gazebo y el oscilador)
están en `simulacion/logs/B6/`. El resumen por corrida es `simulacion/resultados_offline/campana_B6_corridas.csv`.

## Scripts

Requieren Python 3.8 o posterior. Leen los datos de este repositorio y no escriben nada, salvo `vicon_figuras.py` y
`make_figures.py`, que guardan figuras, y `flight_sets.py` con `--csv`.

- Los scripts en español (`b6_mecanismo.py`, `camara_y_vpad.py`, `post_contacto.py`, `mensajes_autopiloto.py`,
  `vicon_figuras.py`) encuentran solos la raíz del repositorio y se corren desde cualquier carpeta:
  `python3 paper/scripts/b6_mecanismo.py`. Solo `vicon_figuras.py` necesita `numpy` y `matplotlib`.
- Los scripts en inglés reciben la raíz del repositorio como argumento y necesitan `numpy`; `make_figures.py`
  además `matplotlib` y `opencv-contrib-python` (`cv2.aruco`). Desde la raíz del repositorio:
  `python3 -I paper/scripts/flight_sets.py .`

| Script | Sección del paper | Qué calcula | Cómo se corre (desde la raíz) |
|---|---|---|---|
| `b6_mecanismo.py` | 9.2, "How the gate lowered the speed" | Velocidad del dron y de la plataforma al tocar, correlación entre la velocidad prevista y la real, abortos y tiempo de aterrizaje por brazo de la ablación B6 (`simulacion/resultados_offline/campana_B6_corridas.csv`) | `python3 paper/scripts/b6_mecanismo.py` |
| `camara_y_vpad.py` | 5.3 y 8.2 | Tiempo y altura de la última medición nueva de la cámara antes del contacto; velocidad de la plataforma al tocar con la reconstrucción estricta | `python3 paper/scripts/camara_y_vpad.py` |
| `post_contacto.py` | 10, "Staying on the platform" | Inclinación después del contacto, salida de motores y tiempo hasta el desarme, por set de parámetros | `python3 paper/scripts/post_contacto.py` |
| `mensajes_autopiloto.py` | 8.2 y 9.3 | Versión de ArduCopter y avisos de pérdida de empuje, failsafe de batería y de radio por sesión del grabador | `python3 paper/scripts/mensajes_autopiloto.py` |
| `vicon_figuras.py` | 4.1 y 9.5; Figuras 2 y 10 | Error horizontal al contacto de M1–M5 y las figuras `fig_platform_motion.pdf` y `fig_vicon_m3.png` | `python3 paper/scripts/vicon_figuras.py` |
| `comun_vuelos.py` | — | Rutas, carpetas de cada set de parámetros y lectura de logs | (módulo, no se corre) |
| `flight_sets.py` | 8.2, "Flight Protocol and Valid Attempts", y 9.3, "Valid attempts" y tabla de vuelos | Intentos en la plataforma por set de parámetros con las reglas de exclusión (a)–(e) del paper; enlaza cada intento con su sesión del grabador para el voltaje de batería al activar y los mensajes del autopiloto | `python3 -I paper/scripts/flight_sets.py . [--csv salida.csv]` |
| `pred_vs_real.py` | 9.3; Figura 9 | Velocidad de contacto prevista por la ventana de contacto (último commit) contra la medida (vU del EKF y, donde se pudo reconstruir la plataforma, vU − vz_pad), con sesgo y RMS por set | `python3 -I paper/scripts/pred_vs_real.py .` |
| `post_contact.py` | 10, "Staying on the platform" | Tiempo del contacto al desarme y PWM de los motores en ese intervalo, para los aterrizajes del set 3 (sesiones 148–168) | `python3 -I paper/scripts/post_contact.py .` |
| `make_figures.py` | 4.2, 9.2 y 9.3; Figuras 3, 8 y 9 | Genera `fig_pad_layout.pdf`, `fig_ablation.pdf` y `fig_flight_prediction.pdf` e imprime los números de esos datos (sesgo y RMS de la predicción en el brazo A, estadísticas de la plataforma en los vuelos con Vicon) | `python3 -I paper/scripts/make_figures.py . paper/figuras` |
| `effective_damping.py` | 5.2, "Control Law and Gain Selection" | Amortiguamiento efectivo del par dominante y margen de fase de los lazos externos (altura y horizontal) con las plantas identificadas y el retardo como aproximante de Padé de orden 4 | `python3 paper/scripts/effective_damping.py` |

`make_figures.py` imprime los vuelos con Vicon como V1–V5; son los mismos que el paper llama M1–M5. La Figura 2
(`fig_platform_motion.pdf`) ya no la genera `make_figures.py`, sino `vicon_figuras.py`.

## Figuras

| Archivo | Figura | Sección | Script |
|---|---|---|---|
| `fig_platform_motion.pdf` | 2, movimiento de la plataforma medido con Vicon | 4.1 | `vicon_figuras.py` |
| `fig_pad_layout.pdf` | 3, pad de aterrizaje con las esquinas calibradas de los marcadores | 4.2 | `make_figures.py` |
| `fig_vehicle_integration.png` | 6, hardware de visión a bordo | 7 | (foto) |
| `fig_flight_cage.png` | 7, jaula de vuelo | 8.1 | (foto) |
| `fig_ablation.pdf` | 8, ablación de la ventana de contacto | 9.2 | `make_figures.py` |
| `fig_flight_prediction.pdf` | 9, velocidad prevista contra medida en vuelo | 9.3 | `make_figures.py` |
| `fig_vicon_m3.png` | 10, vuelo M3 medido con Vicon | 9.5 | `vicon_figuras.py` |

Sets de parámetros: set 1, sesiones 120–136; set 2, 137–147; set 3, 148–168. Los vuelos con Vicon (M1–M5) son de la
sesión del cuarto set (169–170) y no entran en las tasas de éxito.
