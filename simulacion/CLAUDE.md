# simulacion/ (repositorio dron_f450) — contexto para Claude Code

Simulación en Gazebo del aterrizaje autónomo de un F450 sobre una plataforma que oscila en Z (y se mueve en X-Y).
Proyecto universitario (Tec de Monterrey) de Alberto Palacios con Carlos Ortiz (dron real) y Francisco Mayoral (plataforma).
Alberto es responsable de la simulación. La arquitectura de control es la misma en simulación y en el dron real:
primero se prueba aquí y las ganancias que funcionan se pasan al F450.

Responde en español, con tono formal y técnico.

## Entorno (WSL2, Ubuntu 22.04)
- Gazebo Harmonic 8.x; plugin en `~/ardupilot_gazebo/build`; ArduPilot SITL en `~/ardupilot` (tag Copter-4.7.1, igual que el Pixhawk).
- Variables en `~/.bashrc` (bloque `dron_f450_sim`). Usar siempre `/usr/bin/python3` para los scripts.
- Antes se usaba una VM de VMware que solo funcionaba con Ogre 1 (`--render-engine ogre`). En WSL2 hay GPU (D3D12):
  probar primero Ogre 2 (motor por defecto) y volver a `--render-engine ogre` si solo se dibuja el cielo o falla la cámara.
- Factor de tiempo real < 1 es normal: todo el código usa el reloj de simulación.

## Estructura
- `worlds/plataforma_oscilatoria.sdf` (Iris) y `worlds/plataforma_f450.sdf` (F450; usar `--modelo f450` en los scripts).
- `models/oscillating_platform`, `models/iris_downcam`, `models/f450_base`, `models/f450_downcam`.
- `scripts/oscilar_plataforma.py` (perfiles `--perfil seno|suma|cambio|barrido|aleatorio`, `--xy zigzag`), `scripts/trayectoria_xy.py`, `scripts/vision_pad.py`,
  `scripts/ver_camara.py`, `scripts/aterrizaje_pd_ff.py` (control).
- `tools/graficar_log.py`, `tools/comparar_resumen.py` (criterio de 10 cm: `--exy 0.10`), `tools/prueba_offline.py` (sin Gazebo), `tools/medir_altura.py`, `tools/exportar_zigzag.py`.
- `sitl/f450_sitl.parm`, `sitl/f450_realismo.parm`. `real/` = código y configuración del dron real (`config_dron.json`).
- Logs: `logs/aterrizaje_<fecha>.csv` (50 Hz) y `logs/resumen.csv`.
- El README (sección 11) documenta los cambios; mantenerlo al día cuando se modifique algo.

## Cómo correr una prueba (cada proceso en su propia ventana de tmux, con salida a archivo)
1. `gz sim -v4 -r plataforma_f450.sdf` (o con `--render-engine ogre`). Para campañas sin ventana: `gz sim -s -r --headless-rendering ...`
   (comprobar primero que la cámara publica en `/downcam/image`).
2. `/usr/bin/python3 scripts/oscilar_plataforma.py --freq 0.3` (vigilar `junta real`).
3. `cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console`
   - Primera vez con el F450: agregar `-w --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_sitl.parm`.
   - `-w` borra `FRAME_CLASS`/`FRAME_TYPE`: volver a fijar 1 y 1 si aparece el aviso PreArm.
4. `/usr/bin/python3 scripts/aterrizaje_pd_ff.py --modelo f450 --salida actitud --fuente-z vz --ruido-f450 --retraso-f450 --perdida-f450 --perturbacion-f450 --sync --etiqueta <nombre>`
   (sin `--freq`: desde el 17 nov el estimador `auto` mide la frecuencia en línea y la sincronía es por fase).
   Automatizado: `tools/campana_gazebo.py` (una condición), `tools/verificar_gazebo.sh` (3 por condición),
   `tools/campana_b4.sh` (campaña final). Offline: `tools/regresion_offline.py --nombre <version>`.
5. Analizar con `tools/graficar_log.py` y `tools/comparar_resumen.py`.

## Reglas
- Si se reinicia SITL, reiniciar también Gazebo (el chequeo `Relojes: camara/autopiloto` lo detecta).
- Antes de cambiar la lógica de control, correr `tools/prueba_offline.py` como regresión y comparar.
- Criterios de éxito: error al tocar ≤ 10 cm (5 cm deseable), |v_rel| ≤ 0.6 m/s, pose ≥ 20 Hz, aterrizaje ≤ 90 s,
  frecuencias 0.1 / 0.2 / 0.3 Hz (0.5 Hz quedó descartado), ≥ 20 aterrizajes por condición con IC de Wilson al 95 %.
- No cambiar valores por defecto que usa el dron real (`real/`, `config_dron.json`) sin decírselo a Alberto.
- Al terminar una campaña: resumir resultados por condición, fallas y su causa probable.

## Campaña B5 (25 nov 2026)
- Terminada: principal 52/60, como en vuelo 17/20, original 7/10 (`resultados_offline/campana_B5_resumen.md`).
  Pendiente: deriva lateral en el compromiso (todas las fallas) y toques > 0.35 m/s (16 de 90); m1 (`--rt-t-prev`)
  queda como opción experimental, apagada por defecto.
  B5v2 (m1 en todas las condiciones, pareado): 81 frente a 76 de 90 (p = 0.36); a 0.3 Hz toca más rápido. No se adopta.
- El control de B5 es el que voló: `scripts/aterrizaje_sim_f450.py` (capa de tiempo real con `--tiempo-real` y
  detector con anillo) con `--realismo b5` (`scripts/realismo_b5.py`, recalibrado con los vuelos del 23–24 nov;
  ver `resultados_offline/recalibracion_b5.md`). `tools/campana_gazebo.py` lo usa por defecto.
- Plataforma: además de las senoides de la sección 1, la condición "como en vuelo" es `--perfil azar --freq 0.2
  --freq2 0.5 --amp 0.075` (15 cm de carrera, definida por Alberto el 25 nov). 0.5 Hz se admite solo en esa condición.
- Para correr en Gazebo desde este árbol, los lanzadores fijan `GZ_SIM_RESOURCE_PATH` hacia `simulacion/models`
  (el `~/.bashrc` apunta a `~/dron_f450_sim`, el árbol de B4).

## Campaña B6 (1 dic 2026, rama `campana-b6`)
- Ablación pareada de la ventana de contacto (azar 0.2–0.5 Hz, **10 cm** = `--amp 0.05`, zigzag, realismo B5,
  semillas 7001–7020): A completa 19/20, |v_rel| 0.25 m/s; B sin modelo del retardo 16/20, 0.30; C sin compuerta 17/20,
  0.33. A < C en |v_rel| (p = 0.007); A frente a B no es significativo (p = 0.17). `resultados_offline/campana_B6_resumen.md`.
- `--retardo-vz-extra` (aterrizaje_sim_f450.py) se suma a los 0.08 s de realismo B5; calibrado en 0 (T 0.30 s, como
  en vuelo). K de Gazebo 1.09 frente a 1.25 en vuelo (no corregible con retardo).
- `tools/campana_b6.sh` usa la sesión de tmux `b6sim`: `campana_gazebo.py` mata la sesión con el nombre que recibe,
  así que nunca hay que darle el nombre de la sesión donde corre Claude.

## Reglas de realismo (16 nov 2026, definidas por Alberto)

### 1. Lo que NO se puede cambiar (medido en el F450 o definido por el equipo)
Cámara y visión:
- OV9281 1280×800 a 60 Hz, calibración de `real/calib.json` (intrínsecos y distorsión) y la conversión de `vision_pad.CamaraReal`.
- Montaje: lente 0.10 m bajo el Pixhawk, lente a 0.057 m del pad con el dron apoyado (alt_patas 0.157 m),
  arriba de la imagen = cola (cam_yaw 180).
- Pad anidado DICT_4X4_50: ID 1 de 18 cm con ID 2 de 2 cm.
Autopiloto y dron:
- ArduCopter 4.7.1 con `sitl/f450_sitl.parm`, GUIDED_NOGPS con SET_ATTITUDE_TARGET, escala del empuje con WP_SPD_UP/DN.
- Respuesta de actitud medida y el modelo ajustado a ella (Ixx = Iyy 0.015 kg·m², retraso de motor 0.04 s).
  Masa 1.10 kg (solo cambia si Carlos la pesa).
Sensores y perturbaciones, activas en toda prueba que cuente: `--ruido-f450`, `--retraso-f450`, `--perdida-f450`,
`--perturbacion-f450`; altura con `--fuente-z vz`.
Plataforma y prueba:
- Carrera vertical ~25 cm, senoides de 0.1, 0.2 y 0.3 Hz; zigzag X-Y por defecto de la versión X-Y.
- El control no conoce la frecuencia de la plataforma: no pasarle `--freq` con el valor real ni usar datos de la verdad
  de Gazebo (gt_*, joint_state, dynamic_pose) dentro del control. Esos datos solo sirven para evaluar.
- Operación del equipo: el piloto activa la secuencia con el pad centrado; si se pierde el pad, el dron devuelve el
  control al piloto.
Criterios (no se relajan): error al tocar ≤ 10 cm, |v_rel| ≤ 0.6 m/s, pose ≥ 20 Hz, aterrizaje ≤ 90 s,
tasa de éxito con IC de Wilson al 95 %.

### 2. Lo que SÍ se puede cambiar
- La lógica de `aterrizaje_pd_ff.py`: máquina de estados, sincronía, alturas de espera, umbrales, estimadores
  (incluida la estimación de frecuencia en línea), reglas de aborto y de pad perdido.
- Ganancias, siempre que se calcule el margen de fase con la planta de actitud medida del F450 y no baje de 30°. Reportarlo.
- El procesamiento de visión, siempre que siga siendo viable en la Raspberry Pi 5. Medir en la PC el tiempo por cuadro
  antes y después y reportar el cambio relativo.
- Infraestructura: lanzadores, tmux, herramientas de análisis, prueba offline.
- Parámetros del modelo que no se midieron (Izz, efecto suelo, contacto de las patas). Justificar cada cambio y marcarlo
  como estimado en el README.
Si algo solo funciona quitando una condición de la sección 1, no se aplica: se documenta como hallazgo y se indica qué
medición del dron real haría falta.

### 3. Cómo trabajar
- Usar ramas y hacer un commit por cambio, con un mensaje descriptivo.
- Para cada cambio, primero correr la prueba offline (0.1/0.2/0.3 Hz, Z sola y Z con zigzag, 6 corridas por celda)
  contra la versión anterior. Si mejora o empata, correr 3 corridas por condición en Gazebo.
- Antes de cada sesión en Gazebo, confirmar que SITL tiene los parámetros del F450 (MOT_PWM_MIN/MAX 1017/2021,
  ATC_RAT_YAW_P/I, MOT_THST_HOVER).
- El dron real usa la misma lógica de control. Si se cambia algo que comparte `real/aterrizaje_real.py` o
  `config_dron.json`, aplicarlo también ahí, pero no tocar los valores de hardware de `config_dron.json` (puertos,
  cámara, cam_yaw, calibración). Anotar cada cambio en `real/CAMBIOS_PARA_CARLOS.md`: qué cambia en vuelo y cómo probarlo.
- No preguntar en cada paso. Detenerse y preguntar solo si: se necesita cambiar algo de la sección 1; una decisión afecta
  la seguridad del vuelo real; un problema sigue sin resolverse después de tres intentos.

## Pendiente (17 nov 2026)
- Campaña B4 en curso/terminada: `tools/campana_b4.sh`, resultados en `resultados_offline/campana_B4_resumen.md`.
- El límite en Gazebo es la perturbación horizontal medida (README 14.4). Mediciones del F450 real pendientes:
  escalones de actitud en hover (retardo, τ, factor ×1.2) y hover de 60 s con `aterrizaje_real.py` observando.
- El modelo F450 no incluye efecto suelo, contacto real de las patas ni caída de empuje con la batería; la masa (1.10 kg) es provisional.
