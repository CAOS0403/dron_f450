# Simulación del F450 (`simulacion/` de dron_f450) — Aterrizaje sobre la plataforma oscilatoria (Gazebo + SITL)

Paquete para Gazebo Harmonic + ArduPilot SITL (Ubuntu 22.04, VMware).

| Elemento | Archivo | Detalle |
|---|---|---|
| Plataforma | `models/oscillating_platform` | Base de hielo seco/EPS 700 × 600 × 25 mm, superficie a 0.45 m (media). Junta prismática vertical, rango ±0.15 m. **Desde el 8 nov, mesa X-Y** (juntas `mov_x`, `mov_y`, control por fuerza, ±0.95 m útiles) para el zigzag (sección 12). |
| Pad ArUco | (en la plataforma) | `DICT_4X4_50` **anidado**: ID 1 de 0.18 m con el ID 2 de 0.02 m dentro (textura de 0.30 m). |
| Dron | `models/iris_downcam` | `iris_with_ardupilot` oficial + cámara hacia abajo como la OV9281 del F450: 1280×800 @ 60 Hz, HFOV 1.034 rad (fx 1125.7), lente a 5 cm del pad al tocar (sección 11). Tópico `/downcam/image`. |
| Mundo | `worlds/plataforma_oscilatoria.sdf` | Plataforma en el origen; el Iris a 1.5 m al sur, mirando al norte. Sensores con Ogre 1. |
| Oscilación | `scripts/oscilar_plataforma.py` | z(t) = A·sin(2πft) con el **reloj de simulación**, o perfiles no senoidales (`--perfil suma / cambio / barrido / aleatorio`). Con `--xy zigzag`, además el zigzag horizontal (sección 12). |
| Zigzag X-Y | `scripts/trayectoria_xy.py` | Zigzag simétrico ("trenza" de ida y vuelta reflejada, o ida y vuelta por el mismo camino), tramos rectos con trapecio de velocidad que se detienen en cada vértice. Sin Gazebo. |
| Zigzag para la plataforma real | `tools/exportar_zigzag.py` | Vértices [mm] y perfil t, x, y, v, a en CSV + figura, con las mismas opciones `--xy-*`. |
| Cámara | `scripts/ver_camara.py` | Imagen + detección del pad + punto de aterrizaje en el marco del dron. |
| **Control** | `scripts/aterrizaje_pd_ff.py` | Visión → filtro de Kalman (armónico, o `--estimador ca` sin frecuencia) → PD + feedforward → comandos a SITL. Detector de cresta para el contacto (`--sync`). Seguimiento X-Y de la plataforma en movimiento (`--estimador-xy`, sección 12). |
| Visión (módulo) | `scripts/vision_pad.py` | Detección de ID 1 / ID 2 y punto de aterrizaje (lo usan los dos scripts anteriores). |
| Diagnóstico | `tools/graficar_log.py` | Gráfica y números de un log de aterrizaje (oscilación, retardos, saturación). |
| Comparación | `tools/comparar_resumen.py` | Tabla por condición desde `resumen.csv`: tasa de éxito con intervalo de confianza, e_xy, v_rel, RMS. |
| Prueba offline | `tools/prueba_offline.py` | Corre el script de control real contra una cámara sintética y un modelo del vehículo, sin Gazebo (sección 9). |
| Pad imprimible | `tools/generar_pad.py`, `pad_anidado_ID1_180mm_ID2_20mm.pdf` | Regenera la textura y el PDF a escala 1:1 con otros tamaños. |
| SITL como el F450 | `sitl/f450_realismo.parm` | Vertical del EKF solo con barómetro (ruido y deriva), `WP_SPD`, `GUID_*` y moldeado de actitud del F450 (sección 11). |
| Dron real | `real/` | Transición al F450 (`real/LEEME_REAL.md`). |
| Altura del autopiloto | `tools/medir_altura.py` | Ruido y deriva de `relative_alt` y de la integral de `vz` con el dron quieto (SITL o F450). |
| F450 en Gazebo | `models/f450_downcam`, `models/f450_base`, `worlds/plataforma_f450.sdf`, `sitl/f450_sitl.parm` | Modelo del F450 con los parámetros reales del Pixhawk, la cámara con su distorsión y la perturbación medida (sección 11.9). Se regeneran con `tools/generar_modelo_f450.py` y `tools/parametros_sitl.py`. |
| Vuelos del F450 | `tools/analizar_vuelo_f450.py` | Sesiones del grabador + `hover_*.csv`: respuesta de actitud, vibración y monitor de altura, detección, orientación de la cámara y ganancias (sección 11.7). |

## 0. El pad anidado (por qué el ID 2 mide 2 cm y no 5 cm)

El ID 1 de 18 cm tiene 6 × 6 celdas de 3 cm (incluido el borde negro). En `DICT_4X4_50` OpenCV **no corrige ningún bit**, así que cualquier celda que cambie de color hace ilegible el marcador grande. Un cuadro de 5 cm cubre siempre al menos 2 × 2 celdas, y se probaron todas las posiciones: en ninguna se lee el ID 1. Un ID 2 de **2 cm** cabe dentro de **una** celda blanca (fila 2, columna 2, con 5 mm de blanco alrededor):

- de lejos (cámara a más de ~0.9 m) se lee solo el ID 1;
- de cerca (cámara a menos de ~0.7 m) se lee solo el ID 2, hasta ~0.16 m (las patas a ~3 cm de la superficie);
- en el barrido de 0.15 a 1.8 m, con desplazamientos de ±4 cm, inclinación de ±8° y giros de ±30°, se detectó en el 99.9 % de las imágenes.

Con cualquiera de los dos IDs, el script calcula el **mismo punto**: el centro del ID 1. El centro del ID 2 está 1.5 cm a la izquierda y 1.5 cm arriba del centro del ID 1 (L/12 con L = 18 cm), y esa corrección ya está programada.

**Para el pad real:** imprime `pad_anidado_ID1_180mm_ID2_20mm.pdf` en hoja carta **al 100 %** (sin "ajustar a la página"), comprueba con la regla de 100 mm, mide el borde negro de cada marcador y usa esas medidas con `--lado-grande` y `--lado-chico` (en metros). Si prefieres otro tamaño: `python3 tools/generar_pad.py --grande 186 --chico 20 --pdf pad.pdf`.

Alternativa si de verdad quieres el ID 2 de 5 cm: ponerlo **al lado** del ID 1, no dentro. En el barrido funcionó (2.8 % de imágenes sin detección), pero el punto de aterrizaje queda descentrado y ocupa más espacio. El paquete usa el anidado.

## 1. Instalación (una sola vez, o al actualizar el paquete)

1. Clona el repositorio en la carpeta personal de Ubuntu (o actualízalo con `git -C ~/dron_f450 pull`):
   ```bash
   git clone https://github.com/CAOS0403/dron_f450.git ~/dron_f450
   ```
2. En una terminal:
   ```bash
   bash ~/dron_f450/simulacion/install.sh
   source ~/.bashrc
   ```
   Al final debe imprimir `gz-transport Python: OK`, `OpenCV 5.0.0 con aruco: OK`, `scipy ... y pandas ... : OK`, `pymavlink: OK` y `aterrizaje_pd_ff: OK`.

## 2. Ejecutar la simulación (5 terminales)

**Terminal 1: Gazebo**
```bash
gz sim -v4 -r plataforma_oscilatoria.sdf --render-engine ogre
```

**Terminal 2: oscilación de la plataforma**
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --freq 0.3
```
Otros perfiles (sección 8): `--perfil suma`, `--perfil cambio`, `--perfil barrido`, `--perfil aleatorio`.
Con movimiento horizontal (sección 12): `--xy zigzag` (1.60 × 0.90 m a 0.10 m/s por defecto), por ejemplo `--freq 0.2 --xy zigzag` o `--amp 0 --xy zigzag` (solo X-Y). Con el zigzag, lanza esta terminal **después** de `position 1.5 0 0` (paso 3), para que la plataforma arranque bajo el dron.

**Terminal 3: ArduPilot SITL**
```bash
cd ~/ardupilot
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
```
Cuando aparezca `EKF3 IMU0 is using GPS`, en esta misma terminal:
```
mode guided
arm throttle
takeoff 2
```
Cuando llegue a 2 m:
```
position 1.5 0 0
```

**Terminal 4: cámara (opcional, para ver qué detecta)**
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/ver_camara.py
```
Debe decir `ID 1 adelante ... derecha ... abajo ...`. Al bajar el dron cambia a `ID 2`.

**Terminal 5: control de aterrizaje**
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --freq 0.3
```
`--freq` debe ser **la misma** que usaste en la terminal 2 (el filtro de Kalman usa la frecuencia conocida; con `--amp 0` usa `--freq 0`).

Sin conocer la frecuencia (sección 7):
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador ca --sync
```

El script espera el reloj de Gazebo, la telemetría y el dron armado en GUIDED. Después busca el pad y:

1. **alinear:** se coloca a 0.80 m (patas–superficie) sobre el pad, siguiendo la oscilación;
2. **descenso:** cuando el error horizontal es < 5 cm durante 0.8 s, baja a 0.25 m/s respecto a la plataforma (aborta y vuelve a alinear si el error pasa de 12 cm o si pierde el pad 0.5 s);
3. **compromiso:** a 0.20 m (0.40 m con la salida actitud), con el dron centrado (e_xy ≤ 6 cm) y sin deslizar respecto al pad (≤ 0.20 m/s lateral), baja a 0.35 m/s hasta el contacto, sin abortar;
4. **contacto:** desarma (forzado) y muestra el resumen.

Ejemplo del resumen:
```
Resultado:            aterrizo
Tiempo de aterrizaje:    6.5 s simulados   (criterio <= 90 s)
Detecciones del pad:   30.0 Hz (s simulado)  ID1 144, ID2 80
RMS error de altura en el descenso:   1.9 cm
Verdad (Gazebo):      e_xy   3.6 cm [OK <= 10 cm, OK <= 5 cm], v_rel -0.33 m/s [OK <= 0.6]
```
`Verdad (Gazebo)` usa la pose real del dron y de la plataforma (no la ve el controlador) y es la métrica para los criterios de éxito. Cada corrida guarda:
- `~/dron_f450/simulacion/logs/aterrizaje_<fecha>.csv`: todo a 50 Hz, incluidas las columnas `gt_*` de la verdad de Gazebo;
- `~/dron_f450/simulacion/logs/resumen.csv`: una fila por corrida, para comparar campañas.

Para repetir: en MAVProxy `mode guided`, `arm throttle`, `takeoff 2` (el dron ya está sobre la plataforma) y vuelve a lanzar el script.

**Ctrl+C** en la terminal 5 deja al dron manteniendo posición en GUIDED.

### Opciones del script de control

| Opción | Para qué |
|---|---|
| `--solo-observar` | **Primera prueba recomendada.** No manda comandos: solo visión + estimador. Verifica que `plat z` oscile ±0.125 y `med` ≈ 30 Hz. |
| `--sin-ff` | PD sin feedforward (la comparación del simulador en Python). |
| `--estimador ca` | Estimador de aceleración constante: **no usa `--freq`**. Ver sección 7 (límites a 0.5 Hz). |
| `--sync` | Sincroniza el inicio del compromiso con la oscilación **sin usar la frecuencia** (sección 7): por defecto mientras la plataforma sube tras un valle (`--sync-modo subida`). `--sync-modo cresta` lo inicia justo después de una cresta (resultó peor). Sirve con los dos estimadores. |
| `--etiqueta "seno 0.3"` | Texto que se guarda en `logs/resumen.csv` para agrupar la campaña (sección 8). |
| `--k-ff-vel`, `--k-ff-acc` | Ganancias del feedforward de velocidad y aceleración de la plataforma en Z. Por defecto 1 y 1 con `armonico`; 0.5 y 0 con `ca`. |
| `--q-ca 2.0` | Ruido de proceso (jerk) del estimador `ca`. |
| `--sync-nivel 0.25`, `--sync-max 15`, ... | Parámetros de la sincronía (`-h` los lista). `--sync-tol-h` (desactivado) exige un error de altura máximo para empezar el compromiso; a 0.5 Hz empeora el resultado (7.5). |
| `--h-atorado 0.04` | Contacto "atorado": h estimada < 4 cm, h_ref ≤ 0 y sin bajar respecto a la plataforma durante 0.2 s (antes bastaba h < 10 cm, ver 7.5). |
| `--salida velacc` | **Por defecto.** Manda velocidad + aceleración (cascada, ver sección 3). |
| `--salida accel` | Manda la aceleración del PD + FF, como el simulador en Python. **Inestable con los retrasos de ArduPilot** (ver sección 3); solo para comparar. |
| `--salida pva` | Manda posición + velocidad + aceleración de referencia y deja que el PID de posición de ArduPilot la siga. |
| `--salida actitud` | `SET_ATTITUDE_TARGET` en **GUIDED_NOGPS** (el modo del dron real, sin GPS): ángulos del PD horizontal relativo al pad y empuje = tasa de ascenso. Por defecto ωn_xy 0.8, ζ 1.0, ±8°, predicción en Z de 0.25 s, al contacto no desarma. Ver `real/LEEME_REAL.md`. |
| `--fuente-z vfr` | Altura del dron desde VFR_HUD (en SITL simula al dron sin GPS). También `local`, `global` y `auto`. |
| `--sin-limite` | Desactiva el límite de velocidad de acercamiento (activo por defecto, sección 10). No se permite en el dron real. |
| `--adelanto 0.2` | Usa la plataforma predicha 0.2 s adelante (compensa el retraso del vehículo; útil a 0.5 Hz). |
| `--abort-h 0.25` | Error de altura que aborta el descenso [m]. |
| `--lado-grande 0.18 --lado-chico 0.02` | Tamaño real del pad [m]. |
| `--al-tocar land` | Al contacto cambia a LAND en vez de desarmar. |
| `--mav udpin:0.0.0.0:14551` | Si `tcp:127.0.0.1:5762` no conecta (usa la salida UDP de MAVProxy). |
| `--estimador-xy rel / ca / cv` | Modelo X-Y de la plataforma (sección 12). Por defecto `rel` con `--salida actitud` y `ca` con las demás; `cv` es el de antes del 8 nov. |
| `--q-xy-ca 3`, `--k-ff-acc-xy 1` | Jerk de los estimadores X-Y `ca`/`rel` y ganancia del feedforward de aceleración X-Y. |
| `--commit-tol-xy 0.06`, `--commit-tol-vxy 0.20`, `--t-espera-xy 2` | Condiciones X-Y para empezar el compromiso y espera máxima a h_commit (sección 12.2). |
| `--abort-tol-pend 0.2`, `--abort-tol-max 0.20` | Tolerancia de aborto lateral que crece con la altura (0 = 12 cm fijos, como antes). |
| `--t-seguir-sin-pad 1`, `--v-max-plat 0.3`, `--v-subir-sin-pad 0.3` | Pad perdido: seguir la predicción X-Y acotada antes de nivelarse (0 = como el 3 nov). |
| `--wn-xy`, `--wn-z`, `--h-hover`, `--v-descend`, ... | Todos los parámetros del simulador en Python (`-h` los lista). |

## 3. Cómo funciona el control (resumen técnico)

- **Tiempo:** todo usa el reloj de simulación (`/world/plataforma_oscilatoria/clock`). La hora del autopiloto (`time_boot_ms`) se sincroniza con ese reloj, así que cada foto se combina con la **actitud y posición del dron en el instante de la foto** (interpoladas) y no con las actuales.
- **Visión:** `solvePnP` (IPPE_SQUARE) del ID detectado → punto de aterrizaje en la cámara → cuerpo FRD (la cámara está 6 cm bajo `base_link`) → NED local con roll/pitch/yaw → posición de la plataforma = posición del dron + vector relativo.
- **Estimador:** igual que el simulador. En Z, el modelo armónico (p, v, c) con ω = 2πf; en X-Y, desde el 8 nov, aceleración constante de la plataforma (`ca`, con la posición del dron) o el modelo relativo con la aceleración del dron como entrada (`rel`, salida actitud); antes, velocidad constante (sección 12). La medición llega con latencia y se usa `H = F(−latencia)[0]`. El ruido de medición crece con la altura y cuando el marcador ocupa pocos píxeles.
- **Control:** la ley del simulador es `a = Kp(ref − p) + Kd(v_ref − v) + a_ff` con ωn_xy = 2.0, ζ = 0.9, ωn_z = 2.2, ζ = 0.9. `p` es la punta de las patas (base_link − 0.195 m).
- **Salida por defecto (`velacc`), la misma ley en cascada:** como `Kp·e + Kd·ė = Kd·(ė + (Kp/Kd)·e)`, se manda
  `v_cmd = v_ref + (ωn / 2ζ)·(ref − p)` (1.11 s⁻¹ en X-Y, 1.22 s⁻¹ en Z) y `a = a_ff`, con `SET_POSITION_TARGET_LOCAL_NED` de velocidad + aceleración (ArduCopter GUIDED → `velaccel_control_run`). El término derivativo lo pone el lazo de velocidad de ArduPilot, que corre a 400 Hz dentro del autopiloto, sin el retardo de MAVLink, de la VM ni del script.
- Yaw fijo en el inicial, 50 Hz. Si dejan de llegar comandos, ArduPilot frena solo a los 3 s (`GUID_TIMEOUT`).
- **Abortos:** el descenso aborta si el error horizontal pasa de 12 cm, si el error de altura pasa de 25 cm o si se pierde el pad 0.5 s.

### Por qué no se usa `--salida accel` (la primera versión)

En modo aceleración, ArduCopter no aplica la aceleración tal cual: la pasa por un limitador de jerk (`PSC_*_JERK`, 5 m/s³ por defecto), la integra como trayectoria deseada y la sigue con sus propios PID de posición y velocidad. Eso, sumado al retraso de actitud y motores y al de MAVLink + VM + script, se suma a un PD externo con mucha ganancia:

- con ωn = 2.2 y ζ = 0.9, el lazo cruza en ~4.1 rad/s. Con solo 0.2 s de retraso del vehículo, el margen de fase ya es de ~34°, y **cada 0.1 s de retardo adicional quita ~24°**;
- cuando el comando se satura (±3–4 m/s²), el limitador de jerk y los integradores internos de ArduPilot generan un ciclo límite vertical de ~0.4 Hz y casi 1 m de amplitud.

Con un modelo del lazo interno de ArduCopter (limitador de jerk de 5 m/s³, PSC_POS_P = 1, PSC_VEL_P = 2 en X-Y y 5 en Z, retraso de 0.2 s y 40 ms de retardo de comandos), en lazo cerrado con este mismo script y la cámara sintética:

| Salida | f | Aterrizajes | e_xy real | v_rel real | RMS de altura |
|---|---|---|---|---|---|
| `accel` (antes) | 0.3 Hz | 1 de 3 (2 oscilan sin aterrizar) | — | — | 5–15 cm |
| `accel` (antes) | 0.5 Hz | oscilación vertical de ~1 m | — | −1.5 m/s | 77 cm |
| `velacc` | 0.3 Hz | 5 de 5 | 1.3–6.7 cm | −0.27 a −0.45 m/s | 1.9–5.9 cm |
| `velacc` + `--adelanto 0.25` | 0.5 Hz | 3 de 3 | 1.1–3.7 cm | −0.30 a −1.12 m/s | 8–13 cm |

A 0.5 Hz el contacto todavía puede ser duro (una corrida de tres pasó de 0.6 m/s). Eso se ajustará con los logs reales.

**Confirmado con SITL + Gazebo (logs del 29 oct, modo `accel`):** la visión y el estimador funcionaron bien (plataforma estimada a ±2–4 cm de la verdad mientras el dron se movía ±1.3 m) y el lazo vertical siguió la oscilación con ~2 cm de error. La falla fue **horizontal**: una oscilación que crece desde el inicio (~0.75 Hz, inestabilidad lineal) hasta saturar el comando en ±3 m/s² y quedar en un ciclo límite de ~0.3 Hz y ±1–1.5 m, con roll/pitch de ±25°. Identificado de los logs, el paso de aceleración comandada a aceleración real en X-Y tiene 0.1–0.2 s de retardo más un retraso de 0.15–0.3 s y ganancia 1.3–1.7 en señal pequeña (en Z: ~0.1 s y ganancia 1). Con ese vehículo, el modo `accel` reproduce la falla y `velacc` aterriza (7/7, e_xy 0.5–13 cm, v_rel 0.27–0.42 m/s).
- **Diferencia con el simulador en Python:** en la fase de alinear, la altura de referencia también **baja** hacia 0.80 m (en el simulador solo subía porque arrancaba más abajo) y, como feedforward, usa la velocidad de esa rampa.

El modelo del lazo interno es una aproximación; la prueba que cuenta es con ArduPilot SITL y Gazebo en tu VM.

## 4. Datos útiles

- Intrínseca ideal de la cámara: fx = fy = 467.8 px, cx = 320, cy = 240, sin distorsión.
- Marco de la cámara → dron (FRD): adelante = −y_cv, derecha = +x_cv, abajo = z_cv.
- Verdad de la plataforma: `gz topic -e -t /plataforma/joint_state` (junta `lift`, en metros respecto a 0.45 m).
- Zona ciega: el ID 1 deja de caber en la imagen con la cámara a < 0.18 m; el ID 2 se sigue detectando hasta ~0.16 m. Al tocar, la cámara queda a ~0.135 m: solo los últimos ~3 cm son a ciegas (con el marcador de 0.40 m de antes eran ~25 cm).

## 5. Diagnóstico de una corrida

```bash
/usr/bin/python3 ~/dron_f450/simulacion/tools/graficar_log.py            # el log más reciente
/usr/bin/python3 ~/dron_f450/simulacion/tools/graficar_log.py ~/dron_f450/simulacion/logs/aterrizaje_XXXX.csv
```
Imprime la amplitud y frecuencia de la oscilación (altura y X-Y), el ritmo real del lazo, la antigüedad de la telemetría, cuánto se satura el comando y el error del estimador contra Gazebo. También guarda un `.png` junto al CSV, con las fases sombreadas. Funciona también con los logs de la versión anterior.

## 6. Problemas comunes

| Síntoma | Causa / solución |
|---|---|
| `Unable to find uri[model://oscillating_platform]` | Falta `source ~/.bashrc` (o abrir una terminal nueva) tras `install.sh`. |
| La plataforma se ve blanca, sin el pad | Revisa en la terminal 1 si dice `Unable to find file [...pad_anidado.png]`: misma causa de arriba. |
| Solo se ve el cielo | Falta `--render-engine ogre`. |
| `ver_camara.py` no recibe imágenes | Comprueba que existe el tópico: `gz topic -l \| grep downcam`. |
| La plataforma no se mueve | Mira la columna `junta real` de la terminal 2. Si dice que no sigue la consigna, reinicia Gazebo. En la versión anterior la plataforma quedaba atorada en el tope inferior (0.30 m) por un bug de DART con el control por velocidad; desde el 2 nov la junta se controla por fuerza (PID) y los topes están a ±0.25 m. |
| `Arm: Motors: Check frame class and type` | `param set FRAME_CLASS 1`, `param set FRAME_TYPE 1`, `reboot`. |
| `Sin HEARTBEAT en tcp:127.0.0.1:5762` | SITL no está corriendo, o usa `--mav udpin:0.0.0.0:14551`. |
| Se queda en `Esperando dron ARMADO y en GUIDED` | En MAVProxy: `mode guided`, `arm throttle`, `takeoff 2`. |
| `Sin detecciones en 30 s` | El pad no está en la imagen: `position 1.5 0 0` (o mira `ver_camara.py`). |
| Aborta muchas veces en el descenso | Prueba primero `--solo-observar` y revisa que `med` ≈ 30 Hz; luego grafica el log (sección 5). |
| El dron oscila arriba y abajo cada vez más | Es el modo `--salida accel` (ver sección 3). Usa el modo por defecto `velacc`. |
| Con `--estimador ca` a 0.5 Hz se queda en `alinear` | Esperado: sin el modelo periódico el error de altura no baja de ~10–12 cm a 0.5 Hz y no pasa el criterio de 12.5 cm para descender (sección 7). |
| `CONTACTO` con el dron todavía en el aire (el compromiso dura < 0.3 s) | Era la regla "atorado" con h < 10 cm (corregido el 2 nov, sección 7.5). Si vuelve a pasar, revisa `h_est` y `h_ref` al final del log. |
| Con `--salida actitud` se queda en `Esperando dron ARMADO y en GUIDED_NOGPS` | En MAVProxy, después de despegar y colocarlo: `mode GUIDED_NOGPS`. El script nunca cambia de modo. |
| `oscilar_plataforma.py` dice `offset + amplitud maxima ... <= 0.15` | Con `--perfil suma` la amplitud máxima es `--amp + --amp2`; bájalas. |
| La terminal 2 avisa `la mesa X-Y no sigue la consigna` o `junta real` con errores de varios cm | Casi siempre hay **dos** `oscilar_plataforma.py` corriendo (uno anterior sin cerrar) y la plataforma recibe dos consignas. Ciérralos todos (`pkill -f oscilar_plataforma`) y lanza uno. Con uno solo, el error es < 1 mm. |
| `/plataforma/joint_state no trae mov_x/mov_y` | Gazebo cargó el modelo anterior al 8 nov: actualiza el repositorio (`git -C ~/dron_f450 pull`) y reinicia Gazebo (`GZ_SIM_RESOURCE_PATH` apunta a `models/` y `worlds/` de `~/dron_f450/simulacion`; si venías de `~/dron_f450_sim`, vuelve a correr `install.sh`). |
| Con el zigzag aborta por `sin ventana X-Y` o toca con e_xy > 5 cm | La plataforma va demasiado rápido para ωn_xy: con `actitud` y ωn 0.8, hasta 0.10 m/s (sección 12.4). |

## 7. Aterrizar sin conocer la frecuencia (2 nov 2026)

Objetivo: que el aterrizaje funcione sabiendo solo que la plataforma oscila, sin conocer su frecuencia ni su forma. Cambios: `--estimador ca`, el feedforward ajustado para ese estimador y una nueva lógica de sincronía del contacto (`--sync`). Todo lo de esta sección se midió con la prueba offline (sección 9); falta confirmarlo en Gazebo con la campaña de la sección 8.

### 7.1 Estimador `ca` (aceleración constante)

En Z, el filtro tiene estados [p, v, a] y el jerk es ruido blanco con densidad `--q-ca` (2.0 m²/s⁵). No supone periodicidad, así que sigue cualquier movimiento suave. La compensación de latencia es la misma (H = F(−latencia)[0]) y X-Y no cambia.

Su límite es qué tan bien estima cada término a partir de la posición medida a 30 Hz (con el dron a 0.80 m, ruido de ~2.5 cm):

| 0.5 Hz, ±12.5 cm | Amplitud real | Error del `ca` (q = 2) | Error del armónico |
|---|---|---|---|
| velocidad | 0.39 m/s | 0.14 m/s, ganancia 1.32 y −11° | 0.03 m/s |
| aceleración | 1.23 m/s² | 0.82 m/s² | 0.07 m/s² |

La aceleración del `ca` es casi solo ruido (a 0.1–0.3 Hz pasa lo mismo, y peor en proporción). La velocidad sí sirve, pero sale amplificada. Por eso, con `ca`, el feedforward por defecto en Z es **0 en aceleración y 0.5 en velocidad** (`--k-ff-acc`, `--k-ff-vel`). Con el armónico siguen en 1 y 1.

### 7.2 Por qué 0.5 Hz necesita el modelo periódico

La respuesta de velocidad del dron (lazo de ArduPilot más el empuje y el retardo) se atrasa ~48° a 0.5 Hz. Aun con un feedforward de velocidad perfecto, el error de altura queda en ~76 % de la amplitud de la plataforma (~9.5 cm), más el ruido: no pasa de forma confiable el criterio de 12.5 cm para empezar a descender. El armónico funciona porque su aceleración, −ω²(p − c), es limpia y compensa ese atraso.

En la prueba offline, el `ca` a 0.5 Hz aterrizó 2 de 3 veces, una de ellas después de 72 s, y en la tercera no descendió. **Para 0.5 Hz con frecuencia desconocida hace falta estimar la frecuencia en línea** y pasar al modelo armónico; el `ca` queda como respaldo.

Con la frecuencia equivocada, el armónico también falla. Con la plataforma a 0.5 Hz y `--freq 0.3`: con `--sin-ff` no descendió en 2 de 2 corridas (igual que en Gazebo a las 13:50), y con FF aterrizó 1 de 2 (la otra a −0.92 m/s después de 48 s).

### 7.3 Sincronía del contacto (`--sync`)

El compromiso (de 0.20 m a 0.35 m/s) dura ~0.7 s, un tercio del periodo a 0.5 Hz. Para elegir cuándo empezarlo se forzó el inicio en una fase fija de la plataforma (0° = cruce de la media hacia arriba, 90° = cresta, 270° = valle), con 2 corridas por punto, que coincidieron en ±0.03 m/s (a 0.5 Hz y 135° una de las dos perdió el pad):

| Inicio del compromiso | 0° | 45° | 90° | 135° | 180° | 225° | 270° | 315° |
|---|---|---|---|---|---|---|---|---|
| \|v_rel\| a 0.5 Hz, armónico [m/s] | 0.38 | 0.48 | 0.57 | 0.57 | 0.49 | 0.40 | **0.29** | **0.29** |
| \|v_rel\| a 0.3 Hz, `ca` [m/s] | **0.28** | **0.27** | 0.36 | 0.49 | 0.54 | 0.53 | 0.52 | 0.43 |

Como el dron sigue a la plataforma con retraso, el contacto más suave se obtiene empezando **mientras la plataforma sube**. Empezar justo después de la cresta (la primera versión de esta lógica, que dispara a ~125°) es casi la peor fase.

`--sync` (modo `subida`, por defecto) espera a que la plataforma baje a un valle y luego suba `--sync-nivel` (25 %; era 35 % antes de calibrar con Gazebo, ver 7.5) de su pico a pico. Solo usa la altura estimada, nunca la frecuencia. En una senoide eso es ~330° a 0.1, 0.2, 0.3 y 0.5 Hz. Si la plataforma está casi quieta (< 2 cm pico a pico en 4 s), se compromete enseguida. Si en `--sync-max` (15 s) no reconoce el patrón, se compromete en cuanto la plataforma no esté bajando. La espera máxima es de ~1 periodo (~11 s a 0.1 Hz).

| \|v_rel\| en el contacto [m/s] | `--sync` (subida) | `--sync-modo cresta` | sin `--sync` |
|---|---|---|---|
| seno 0.3 Hz, `ca` | 0.33–0.37 | 0.43–0.47 | 0.32–0.50 |
| seno 0.5 Hz, armónico | 0.33–0.35 | 0.57–0.58 | 0.25–0.55 |
| suma 0.2 + 0.45 Hz, `ca` | 0.31–0.33 | 0.47–0.50 | 0.41–0.46 |
| cambio 0.2 ↔ 0.4 Hz, `ca` | 0.27–0.29 | 0.59–0.62 (2/3 fuera de criterio) | 0.12–0.61 |

Sin sincronía, el resultado depende de en qué fase cae el contacto. Con el modo `subida` es bajo y repetible. La fase óptima depende del atraso del vehículo; con el modelo calibrado con Gazebo (7.5) se movió ligeramente antes, a 270–315° a 0.5 Hz y 315–0° a 0.3 Hz. Las tablas de esta sección y la 7.4 son del modelo sin calibrar.

### 7.4 Resultados offline (2 nov 2026, 3 corridas por condición, `--sync`)

| Perfil de la plataforma | Armónico: éxito · RMS h · \|v_rel\| | `ca`: éxito · RMS h · \|v_rel\| |
|---|---|---|
| seno 0.1 Hz | 3/3 · 2.2 cm · 0.43 | 3/3 · 2.5 cm · 0.43 |
| seno 0.2 Hz | 3/3 · 2.7 cm · 0.42 | 3/3 · 5.3 cm · 0.41 |
| seno 0.3 Hz | 3/3 · 2.4 cm · 0.40 | 3/3 · 4.8 cm · 0.35 |
| seno 0.5 Hz | 3/3 · 3.6 cm · 0.34 | **2/3** · 11.3 cm · 0.20 (1 sin descender; otra a los 72 s) |
| suma 0.2 + 0.45 Hz | 3/3 (con f = 0.2) · 5.5 cm · 0.23 | 3/3 · 5.0 cm · 0.32 |
| cambio 0.2 ↔ 0.4 Hz cada 10 s | 3/3 (con f = 0.2) · 3.2 cm · 0.40 | 3/3 · 7.9 cm · 0.27 |
| aleatorio 0.1–0.5 Hz | 3/3 (con f = 0.1) · 3.5 cm · 0.38 | 3/3 · 3.2 cm · 0.38 |

Éxito = aterrizó con e_xy ≤ 5 cm, |v_rel| ≤ 0.6 m/s y en ≤ 90 s (el e_xy de todas las corridas quedó entre 0.1 y 3.3 cm). RMS h es el error de altura en el descenso; |v_rel| es la mediana.

**Lectura:**
- Sin conocer la frecuencia, el `ca` cumple todos los criterios hasta 0.3 Hz y con los tres perfiles no senoidales. Su error de altura es ~2 veces el del armónico a 0.2–0.3 Hz, pero el contacto es igual de suave gracias a la sincronía.
- En estas pruebas, el armónico con una frecuencia "nominal" toleró los perfiles no senoidales, porque su ruido de proceso absorbe la diferencia. Falla cuando la frecuencia dominante es la equivocada (0.3 contra 0.5 Hz).
- 0.5 Hz es el límite del enfoque sin modelo; el siguiente paso es estimar la frecuencia en línea (7.2).

Los resúmenes de estas corridas están en `resultados_offline/`: la campaña con `--sync` (modo subida), la comparación con el modo cresta y sin sincronía, y el barrido de fase.

### 7.5 Primera campaña en Gazebo (2 nov 2026, 1 corrida por condición) y correcciones

| Condición | Resultado | \|v_rel\| [m/s] | RMS h [cm] |
|---|---|---|---|
| seno 0.1 Hz: armónico / `ca` | aterrizó / aterrizó | 0.43 / 0.45 | 3.0 / 3.1 |
| seno 0.2 Hz: armónico / `ca` | aterrizó / aterrizó | 0.46 / 0.42 | 2.9 / 4.2 |
| seno 0.3 Hz: armónico / `ca` | aterrizó / aterrizó | 0.45 / 0.32 | 3.5 / 5.8 |
| seno 0.3 Hz `ca`: modo cresta / sin sync | aterrizó / aterrizó | 0.55 / 0.35 | 8.3 / 6.7 |
| seno 0.5 Hz: armónico | **0.81: fuera de criterio** | 0.81 | 5.5 |
| seno 0.5 Hz armónico: modo cresta / sin sync | 0.70 fuera / aterrizó | 0.70 / 0.37 | 8.7 / 4.5 |
| seno 0.5 Hz: `ca` | no descendió (90 s) | — | — |
| suma 0.2 + 0.45 Hz: armónico / `ca` | aterrizó / aterrizó | 0.33 / 0.29 | 6.9 / 5.3 |
| cambio 0.2 ↔ 0.4 Hz: armónico / `ca` | aterrizó / aterrizó | 0.47 / 0.52 | 9.6 / 10.1 |
| aleatorio 0.1–0.5 Hz: armónico / `ca` | aterrizó / aterrizó | 0.40 / 0.44 | 3.3 / 3.2 |

e_xy real ≤ 0.4 cm en todas. Detección 29.4–30.2 Hz.

**Falla a 0.5 Hz con `--sync` (falso contacto).** Mientras el dron esperaba a 20 cm, la plataforma subía a 0.4 m/s y, por el atraso del dron, dejó solo **4 cm** de separación al empezar el compromiso. La regla de contacto "atorado" (h estimada < 10 cm y sin bajar respecto a la plataforma durante 0.2 s) se cumplió en el aire: el script desarmó a ~5–7 cm, con la plataforma subiendo. El −0.81 m/s es el golpe de esa caída, no un descenso rápido (el compromiso duró 0.20 s, contra 0.7–1.0 s en las demás corridas). **Corrección:** "atorado" ahora exige h estimada < 4 cm (`--h-atorado`) y h_ref ≤ 0. En los 17 contactos reales de la campaña, la h estimada fue ≤ 1.1 cm y h_ref < −4 cm, así que se siguen detectando igual.

**Calibración de la prueba offline.** Con `vcU` y `vU` de los 17 logs se ajustó la respuesta vertical del dron: P de velocidad 3 (no 5), retraso 0.12 s (no 0.06) y 40 ms de retardo. Con el modelo calibrado, el barrido de fase del compromiso da (2 corridas por punto):

| Inicio del compromiso | 0° | 45° | 90° | 135° | 180° | 225° | 270° | 315° |
|---|---|---|---|---|---|---|---|---|
| \|v_rel\| a 0.5 Hz, armónico | 0.46–0.55 | 0.67–0.69 | 0.74–0.75 | 0.67 | 0.54–0.57 | 0.36–0.43 | **0.14** | **0.18–0.29** |
| \|v_rel\| a 0.3 Hz, `ca` | **0.20–0.23** | 0.30–0.35 | 0.47–0.48 | 0.57–0.63 | 0.59–0.61 | 0.64–0.65 | 0.47–0.54 | 0.28–0.37 |

Por eso `--sync-nivel` pasó de 0.35 a **0.25** (~330°). Se probó también exigir un error de altura máximo antes de empezar el compromiso (`--sync-tol-h 0.06`). A 0.5 Hz rechaza justo la ventana buena (con la plataforma subiendo, la separación siempre se reduce), así que el compromiso cae en mala fase: −0.68 m/s en 3 de 3. Por eso queda desactivado.

**Verificación offline con el modelo calibrado y las correcciones:**

| Condición | Corridas | \|v_rel\| [m/s] |
|---|---|---|
| seno 0.5 Hz, armónico, `--sync` | 3/3 | 0.34–0.37 |
| seno 0.3 Hz, armónico, `--sync` | 2/2 | 0.35–0.40 |
| seno 0.3 Hz, `ca`, `--sync` | 3/3 | 0.29–0.32 |
| seno 0.2 Hz, `ca`, `--sync` | 2/2 | 0.37–0.39 |
| suma 0.2 + 0.45 Hz, `ca`, `--sync` | 2/2 | 0.28–0.32 |
| cambio 0.2 ↔ 0.4 Hz, `ca`, `--sync` | 2/2 | 0.16–0.47 |

En las 3 corridas a 0.5 Hz la separación al empezar el compromiso fue de 3.5–5 cm, como en Gazebo, y la regla anterior habría desarmado a 6–7 cm. Con la corrección aterrizaron.

## 8. Campaña de comparación en Gazebo

Objetivo: comparar el estimador armónico (con la frecuencia correcta) contra el estimador sin frecuencia (`ca`), y comprobar con perfiles no senoidales que el sistema no depende de conocer la frecuencia. Cada corrida agrega una fila a `logs/resumen.csv`; la `--etiqueta` agrupa la condición.

Por cada condición: lanza la terminal 2 con el perfil, despega y coloca el dron (terminal 3), y repite la terminal 5 las veces que quieras (`mode guided`, `arm throttle`, `takeoff 2` entre corridas). La plataforma puede seguir oscilando entre corridas.

**Senoidales** (`F` = 0.1, 0.2, 0.3 y 0.5):
```bash
# terminal 2
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --freq F
# terminal 5: armonico con la frecuencia correcta
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador armonico --freq F --sync --etiqueta "seno F Hz | armonico"
# terminal 5: sin frecuencia
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador ca --sync --etiqueta "seno F Hz | ca"
```

**No senoidales** (el armónico recibe la frecuencia "nominal", como si se supusiera conocida):
```bash
# suma de 0.2 y 0.45 Hz
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --perfil suma --amp 0.08 --freq 0.2 --amp2 0.05 --freq2 0.45
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador ca --sync --etiqueta "suma 0.2+0.45 | ca"
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador armonico --freq 0.2 --sync --etiqueta "suma 0.2+0.45 | armonico (f=0.2)"

# frecuencia que salta 0.2 <-> 0.4 Hz cada 10 s
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --perfil cambio --freq 0.2 --freq2 0.4 --t-cambio 10
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador ca --sync --etiqueta "cambio 0.2<->0.4 | ca"
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador armonico --freq 0.2 --sync --etiqueta "cambio 0.2<->0.4 | armonico (f=0.2)"

# irregular: 4 senos al azar entre 0.1 y 0.5 Hz
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --perfil aleatorio --freq 0.1 --freq2 0.5 --semilla 3
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador ca --sync --etiqueta "aleatorio 0.1-0.5 | ca"
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --estimador armonico --freq 0.1 --sync --etiqueta "aleatorio 0.1-0.5 | armonico (f=0.1)"
```
También existe `--perfil barrido` (la frecuencia varía suavemente entre `--freq` y `--freq2` con periodo `--t-mod`).

**Para comparar la sincronía del contacto** (opcional): repite una condición con `--sync-modo cresta` y sin `--sync`, cambiando la etiqueta.

**Tabla final:**
```bash
/usr/bin/python3 ~/dron_f450/simulacion/tools/comparar_resumen.py --desde "2026-11-02 21:00"     # solo las corridas de la campaña nueva
```
Imprime por condición la tasa de éxito (aterrizó, e_xy ≤ 5 cm, |v_rel| ≤ 0.6 m/s, ≤ 90 s, con la verdad de Gazebo) con su intervalo de confianza de Wilson al 95 %, la mediana y el peor caso de e_xy y |v_rel|, el RMS de altura y la espera de sincronía. `--csv tabla.csv` la guarda para el paper. El `resumen.csv` de versiones anteriores se convierte solo a las columnas nuevas la primera vez (sus filas quedan como `armonico`).

Con 3 corridas por condición el intervalo es muy ancho (3/3 = 44–100 %). Para el paper conviene repetir al menos las condiciones finales hasta el número que fijaron (≥ 20).

## 9. Prueba offline (sin Gazebo)

`tools/prueba_offline.py` corre la clase `Aterrizaje` **real** del script de control (visión, estimador, sincronía, máquina de estados, logs y `resumen.csv`) contra un mundo modelado en Python:

- cámara sintética de 1280×800 (la geometría de la OV9281, desde el 3 nov) a 30 Hz que proyecta la textura real del pad con la pose verdadera del dron (la detección y el `solvePnP` son los mismos del script);
- plataforma con los mismos perfiles de `oscilar_plataforma.py`;
- vehículo: P de velocidad (2 en X-Y, 3 en Z), retraso de actitud y empuje (0.15 s / 0.12 s), 40 ms de retardo de comandos, ráfagas suaves; telemetría a 50 Hz con 10 ms de retardo. El eje Z está ajustado a los logs de Gazebo del 2 nov (7.5).
- `--sensores-f450`: telemetría vertical como la medida en el F450 sin GPS (barómetro con 12 cm de ruido y deriva; vz con 1.2 cm/s, entera en cm/s). `--telem-hz 4` simula el stream de MAVProxy sin `SET_MESSAGE_INTERVAL`.
- Desde el 8 nov: la plataforma se traslada con `--xy zigzag` (las mismas opciones `--xy-*` de `oscilar_plataforma.py`) y el dron apoyado se mueve con ella; `--vibracion 0.4` (sd de la actitud de la cámara por cuadro, en grados), `--arrastre 0.2` (arrastre lineal del dron, 1/s), `--sesgo-nivel R P` (sesgo del IMU, grados), `--tapar INICIO DURACION` (cámara tapada) y `--campana-xy` (matriz de la sección 12.4). La cámara sintética no tiene ruido propio (0.01 mm de desviación en la posición del pad): sin `--vibracion` el error X-Y de la medición es irrealmente bajo.

```bash
cd ~/dron_f450/simulacion
python3 tools/prueba_offline.py --freq 0.3 -- --estimador ca --sync          # una corrida
python3 tools/prueba_offline.py --perfil suma --amp 0.08 --freq 0.2 --amp2 0.05 --freq2 0.45 \
    --repeticiones 3 -- --estimador ca --sync
python3 tools/prueba_offline.py --campana --repeticiones 3                  # la matriz de la sección 8 (~45 min)
python3 tools/comparar_resumen.py logs_offline/resumen.csv
```
Lo que va después de `--` son opciones de `aterrizaje_pd_ff.py`. Los logs van a `logs_offline/` y no se mezclan con los de Gazebo; `graficar_log.py` también los lee. Solo necesita Python, NumPy y OpenCV (no usa Gazebo ni pymavlink), así que corre también fuera de la VM. `--verbose` muestra la salida del script y `--rtf 2` corre al doble de velocidad si la máquina lo permite.

**Qué tan confiable es:** con el eje Z ajustado a los logs de Gazebo (error de velocidad 0.044 m/s contra 0.11 m/s del modelo inicial), reproduce lo medido en la VM. Empezar el compromiso en la cresta da −0.75 m/s a 0.5 Hz (Gazebo: −0.70) y ~−0.6 m/s a 0.3 Hz (Gazebo: −0.55). El `ca` a 0.5 Hz no desciende, igual que en Gazebo. La configuración de la corrida de las 13:50 (`--sin-ff --freq 0.3` con la plataforma a 0.5 Hz) tampoco desciende en 90 s. El error horizontal es de ~1 cm, como en Gazebo. **No sustituye a Gazebo + SITL:** el modelo del vehículo es aproximado (sin limitador de jerk ni integradores de ArduPilot) y la cámara no tiene iluminación ni desenfoque por movimiento. Úsalo para revisar la lógica y elegir qué probar; los números para el paper salen de la VM.

## 10. Dron real y límite de acercamiento (3 nov 2026)

La transición al F450 está en `real/` y se explica en **`real/LEEME_REAL.md`**: cómo encaja con el control de Carlos (GUIDED_NOGPS con `SET_ATTITUDE_TARGET`, sin fuente de posición), la configuración (`real/config_dron.json`), la prueba en banco (`real/prueba_camara.py`), el ensayo en Gazebo con `--salida actitud` y el orden de las pruebas.

**Límite de acercamiento (activo en todos los modos).** En vertical, el comando nunca acerca el dron a la plataforma más rápido que v_lim = (h − `--seg-h-min`) / `--seg-t` (5 cm y 0.7 s por defecto). En el compromiso se permite al menos `--seg-v-contacto` (0.45 m/s) para poder tocar; fuera del compromiso, por debajo de 5 cm, obliga a alejarse hasta `--seg-v-alejar` (0.5 m/s). Si actúa, también se anula el feedforward de aceleración hacia abajo. El resumen dice cuántos segundos estuvo activo, y el log tiene la columna `seg`. El motivo es el contacto no buscado durante un aborto en Gazebo a 0.5 Hz (sección 7.5): el dron tardaba ~0.6 s en invertir la velocidad.

**Prueba offline con salida actitud.** `tools/prueba_offline.py` modela el vehículo en GUIDED_NOGPS (ángulo con retraso `--tau-ang`, aceleración horizontal g·tan(ángulo), tasa de ascenso con el lazo vertical ajustado a Gazebo) y una deriva lenta de la altura (`--ruido-z`). `--kv-z` y `--tau-z` permiten un vehículo vertical más lento. Resultados en `real/LEEME_REAL.md` (1.1) y en `resultados_offline/`.

## 11. Simulación más parecida al F450 real (3 nov 2026)

Con los datos que reunió Carlos (`REPORTE_F450.md`: parámetros del Pixhawk, calibración, medidas del montaje, telemetría sin GPS) se cambió lo siguiente. Lo del dron real está en `real/LEEME_REAL.md`, sección 2.

| Qué | Antes | Ahora | Por qué |
|---|---|---|---|
| Cámara de Gazebo | 640×480 @ 30 Hz, HFOV 1.20 rad (69°), 6 cm bajo base_link | **1280×800 @ 60 Hz, HFOV 1.034 rad (59°), fx 1125.7**, 14.5 cm bajo base_link, `near` 0.01 m | Igual a la OV9281 calibrada. Al tocar, el lente queda a 5 cm del pad, como en el F450 (antes a 13.5 cm). Cambia cuándo se sale de la imagen cada marcador: el ID 1 a los 20 cm de las patas, el ID 2 en los últimos 2–8 cm |
| Telemetría vertical | `LOCAL_POSITION_NED` de SITL con GPS | `--fuente-z vz`: integral de la `vz` del EKF | El F450 sin GPS solo tiene el barómetro, que se mueve 0.65 m en 60 s quieto. Con él, la mitad de los contactos caen en mala fase (offline) |
| Tasas MAVLink | `SET_MESSAGE_INTERVAL` una vez | Repetido cada 2 s, tasa medida, `--tasa-min` | MAVProxy publica a 4 Hz, y un `REQUEST_DATA_STREAM` (de MAVProxy o de Mission Planner) puede regresar las tasas a esa frecuencia |
| SITL | Parámetros por defecto del iris | `sitl/f450_realismo.parm` (opcional) | Vertical del EKF solo con barómetro (`EK3_SRC1_VELZ 0`, `SIM_BARO_RND 0.10`, `SIM_BARO_DRIFT 0.005`), `WP_SPD_UP/DN` 2.5/1.5, `GUID_OPTIONS 0`, `ATC_INPUT_TC 0.1` |
| Arnés offline | — | `--sensores-f450`, `--telem-hz` | Ruido y deriva del barómetro, ruido y cuantización de la `vz`, como lo medido |

**Distorsión:** no se simula. En el dron, la distorsión fuerte de la lente (k1 = −0.46) la corrige la calibración dentro del `solvePnP`, con 0.12 px de error. Lo que importa para el control es el campo de visión, y ese ya es igual.

**Lo que todavía no se parece y por qué no se cambió:**
- **Física y respuesta de actitud del F450.** El iris pesa ~1.5 kg y mide 0.55 m entre motores; el F450 mide 0.46 m y su masa total falta pesarla (powerbank 390–400 g, LiPo 140–150 g, más marco, motores A2212 920 KV, hélices 9.4×5 in, ESC y electrónica). Sin un vuelo estacionario del F450 no se conoce su respuesta de actitud (`MOT_THST_HOVER` = 0.6875 no se aprendió en vuelo). Cambiar la masa del modelo sin eso no haría la simulación más fiel. Tampoco se cargan las ganancias de rate del F450 (`ATC_RAT_*` = 0.135, sin autotune): sobre la física del iris no representan a ningún dron.
- **Desenfoque por movimiento e iluminación:** Gazebo no lo simula. En el dron se limita con exposición fija (4 ms).
- **Latencia de la cámara:** en el F450 son 22.8 ms del sensor al resultado; el filtro la compensa con el timestamp del cuadro, igual en los dos.

**Comprobación offline con la cámara nueva** (3 corridas por condición, `resultados_offline/camara_ov9281.txt`): aterrizaron las 24 corridas de 0.1 a 0.5 Hz. Con la configuración de Gazebo (`velacc`), 12 de 12 dentro de criterio. Con la del dron real (`actitud` + `--sensores-f450` + `vz`), 8 de 12: las 4 restantes tocaron con 5.3–8.8 cm de error horizontal, por las ganancias horizontales conservadoras (`real/LEEME_REAL.md`, 1.1), que se podrán subir cuando se mida la respuesta de actitud real.

**Comandos en la VM** (lo demás, como en la sección 2):
```bash
# terminal 3: SITL con la vertical del F450 (la primera vez con -w)
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console -w \
    --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_realismo.parm
# terminal 5: el mismo modo que el dron real
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --salida actitud --estimador armonico \
    --freq 0.3 --sync --fuente-z vz --tasa-min 20 --etiqueta "F450 0.3 Hz"
#   (despegar en GUIDED como siempre y pasar a GUIDED_NOGPS: real/LEEME_REAL.md, sección 3)
# para comparar con el barometro: --fuente-z global
```
Si el RTF de Gazebo baja mucho con la cámara a 1280×800 @ 60 Hz, bajar `update_rate` a 30 en `models/iris_downcam/model.sdf`. Los resultados de Gazebo anteriores al 3 nov usan la cámara vieja: no se mezclan con los nuevos en una misma tabla (usar `--etiqueta`).

### 11.1 Etapa A en Gazebo (3 nov 2026, cámara nueva, 1 corrida por frecuencia) y correcciones

| Frecuencia | Resultado |
|---|---|
| 0.1 Hz | Aterrizó: e_xy 0.1 cm, v_rel −0.47 m/s |
| 0.2 Hz | Pad perdido: nunca salió de alinear; el dron llegó a 1.7 cm de la plataforma y luego se alejó 6 m |
| 0.3 Hz | Pad perdido: abortó el descenso (e_xy 12 cm), oscilación horizontal de ±20 cm y luego se alejó 3 m |

**Causa 1: el ID 1 dejó de leerse.** El ID 2 anidado impide que OpenCV acepte el ID 1 en cuanto la cámara resuelve el ID 2 (el ID 1 aparece entre los candidatos rechazados aunque la imagen sea perfecta). Con 640×480 eso pasaba por debajo de ~0.9 m; con 1280×800, por debajo de ~1.6 m. El control usó el ID 2 desde 1.7 m, con 12–15 px. En Gazebo, a ese tamaño, su profundidad salió con +12 a +20 cm de error, y la altura estimada de la plataforma se equivocó hasta 35 cm. A 0.1 Hz el error era menor y la plataforma lenta, y aterrizó. La prueba offline no lo mostró: su render da menos error (+1–4 cm) con el ID 2 pequeño. Además, el dron real tiene la misma cámara y habría tenido el mismo problema.
**Corrección (`vision_pad.py`):** si el ID 1 no aparece en la imagen completa, se busca en la imagen reducida a 1/2, 1/4 y 1/8 y sus esquinas se refinan en la completa; se descartan marcadores de menos de 20 px (`PX_MIN`); `errorCorrectionRate` 1.0 (DICT_4X4_50 admite 1 bit). Barrido sintético: ID 1 en el 100 % de las imágenes de 0.6 a 2 m (antes 0 % por debajo de 1.6 m), 60–90 % a 0.4–0.5 m, y por debajo el ID 2 con ≥ 56 px. Costo: 2–3 ms por cuadro en la PC.

**Causa 2: sin pad, el dron siguió la predicción.** En alinear, al perder el pad, el filtro X-Y extrapolaba una velocidad estimada con ruido (0.35 m/s) y el control la siguió durante 8 s. **Corrección:** después de `--t-nivelar` (0.3 s) sin pad, fuera del compromiso y en cualquier salida, la velocidad X-Y estimada se pone en 0, el dron mantiene su posición (velacc) o se nivela (actitud), no se acerca a la plataforma y, si está por debajo de `--h-hover`, sube a 0.2 m/s para recuperar el pad. Probado offline tapando la cámara 3 s: el dron se movió 3 cm y luego aterrizó.

Regresión offline con las dos correcciones (3 corridas, 0.2 y 0.3 Hz): 12/12 aterrizajes; `velacc` con e_xy ≤ 3 cm. Falta repetir la etapa A en Gazebo.

### 11.2 Etapa A repetida (3 nov 2026, 6 corridas): fallas intermitentes por atraso de los mensajes de Gazebo

Con las correcciones de 11.1, el control ya usa el ID 1 (bien). Aterrizaron 3 de 6 (0.3 Hz: 2 de 3; 0.2 Hz: 1 de 3). En las 3 fallas y en las 2 de la etapa A anterior, la altura del dron que da SITL va **0.53 s adelantada** respecto a la verdad de Gazebo. En las 4 corridas buenas la diferencia es de 0.01–0.02 s. No hay valores intermedios: o hay atraso de ~0.5 s o no hay.

**Causa:** la callback de la cámara convertía cada imagen de 1280×800 a gris en Python (~10–25 ms en la VM, 60 imágenes por segundo simulado). gz-transport entrega todos los tópicos por el mismo hilo, así que el reloj, la pose y las imágenes se atrasaban juntos, unos 0.5 s, y la cola ya no se vaciaba. El reloj de Gazebo atrasado hacía que el script emparejara cada imagen con la posición del dron de 0.5 s después. El error en la altura de la plataforma era la velocidad vertical del dron × 0.5 s (hasta 50 cm). La cámara y la verdad iban igual de atrasadas, por eso `h_cam` coincidía con la verdad y el error no se veía en la imagen.

**Corrección:** la callback solo guarda los bytes; la conversión (con `cv2.cvtColor`, ~1 ms) se hace en el lazo de visión y solo para la imagen que se usa. El script mide además el atraso de entrega con la hora de sistema del mensaje de reloj de Gazebo y lo reporta:
- en vivo, `AVISO: las imagenes llegan con X s de atraso` si pasa de 0.15 s durante 30 imágenes;
- en el resumen, `Edad de las imagenes al procesarlas: mediana ... p95 ...`; si el p95 pasa de 150 ms, lo marca como no confiable.

Si el aviso aparece aun así, bajar la cámara a 30 Hz:
```bash
sed -i 's#<update_rate>60</update_rate>#<update_rate>30</update_rate>#' ~/dron_f450/simulacion/models/iris_downcam/model.sdf
```
y reiniciar Gazebo. No afecta al dron real: ahí la cámara se lee con picamera2 y la hora de cada cuadro sale del sensor.

### 11.3 Campaña en Gazebo con las correcciones (4 nov 2026, 3 corridas por condición)

Cámara OV9281 a 60 Hz, RTF 0.57–0.68, detección 53–60 Hz. Telemetría y verdad de Gazebo alineadas: el desfase ajustado es de 0–9 ms (antes 0.53 s en las corridas que fallaban).

| Condición | Aterrizajes | e_xy al tocar | \|v_rel\| | RMS de altura |
|---|---|---|---|---|
| A: `velacc` (GUIDED), 0.1/0.2/0.3 Hz | 9/9 | 0.0–0.1 cm | 0.34–0.46 m/s | 2.0–4.2 cm |
| B: `actitud` (GUIDED_NOGPS), `--fuente-z vz` | 10/10 | 0.4–2.1 cm | 0.36–0.48 m/s | 2.6–5.0 cm |
| B: `actitud`, `--fuente-z global` | 9/9 | 0.2–2.1 cm | 0.36–0.47 m/s | 2.6–4.5 cm |

Las 28 dentro de criterio (e_xy ≤ 5 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s), siempre con la plataforma subiendo o en la cresta al tocar. Pruebas de seguridad con salida actitud: cambio de modo a mitad del descenso (`cancelado` en el acto), Ctrl+C (`interrumpido`) y contacto sin `--al-tocar desarmar` (aterrizó, desarme a mano).

**Lo que esta campaña no probó: el ruido del barómetro.** En las tres condiciones, la altura del dron que usó el script coincide con la de Gazebo con 0.3 cm de desviación y 1.5 cm de pico a pico. `relative_alt` debió desviarse varios cm por `SIM_BARO_DRIFT 0.005`. Por eso `vz` y `global` dieron lo mismo. Las causas están en 11.4: el script ignoraba `--fuente-z` en simulación, y el barómetro de SITL no se mueve en este montaje. Para comprobarlo, con el dron en el piso y desarmado:
```bash
/usr/bin/python3 ~/dron_f450/simulacion/tools/medir_altura.py --segundos 60
```
Imprime los `SIM_BARO_*` cargados y la desviación y el pico a pico de `relative_alt` y de la integral de `vz`, para compararlos con el F450 real (12 cm y 65 cm). Si `relative_alt` sale muy por debajo, subir `SIM_BARO_DRIFT` (p. ej. 0.01) o `SIM_BARO_RND` con `param set` y medir otra vez. En el dron real, la misma herramienta con `--mav udpin:127.0.0.1:14552` reemplaza el paso de deriva de `prueba_camara.py`.

### 11.4 Por qué las corridas B con `vz` y con barómetro dieron lo mismo (4 nov 2026)

Hubo dos causas:
1. **Error del script:** en simulación, `main()` creaba el enlace MAVLink sin pasarle `--fuente-z`. Todas las corridas B usaron LOCAL_POSITION_NED, aunque se pidiera `vz` o `global`. Ya está corregido (el dron real no estaba afectado: `real/aterrizaje_real.py` sí la pasaba). Al arrancar, el script imprime `Altura del dron desde: ...`; debe decir la fuente pedida.
2. **El barómetro de SITL no se mueve en este montaje:** con `SIM_BARO_RND 0.1`, `SIM_BARO_DRIFT 0.005` y `EK3_SRC1_VELZ 0` cargados, `medir_altura.py` midió 0.0 cm de variación en las tres alturas durante 60 s. En vuelo tampoco se vio (11.3).

**Solución para la simulación: `--ruido-f450`.** El script agrega a la telemetría de SITL el ruido medido en el F450: deriva de la altura (Ornstein-Uhlenbeck, sd 12 cm, 3 s) y ruido + sesgo en la `vz` (sd 1.2 cm/s, entera en cm/s). Medido con `medir_altura.py --ruido-f450`: `relative_alt` sd 10 cm y 54 cm de pico a pico en 60 s, `vz` sd 1.2 cm/s (F450: 12 cm, 65 cm, 1.2 cm/s). `real/aterrizaje_real.py` no lo acepta.

Con esto, la comparación de la sección 2.1 de `real/LEEME_REAL.md` se puede repetir en Gazebo (salida `actitud`, `--ruido-f450`, `--fuente-z vz` contra `--fuente-z global`). No hace falta `f450_realismo.parm` para eso. Si se usa con `-w`, hay que volver a fijar `FRAME_CLASS 1` y `FRAME_TYPE 1` (aviso `PreArm: Motors: Check frame class and type`).

**Chequeo de arranque (4 nov, noche).** Con `--ruido-f450` y `--fuente-z vz`, el script reportó `Telemetria: vz a 0 Hz, ATTITUDE a 0 Hz` y no voló. La telemetría sí llegaba: `tasa()` decidía si los mensajes eran viejos usando la sincronía entre el reloj de Gazebo y el del autopiloto, y esa sincronía se rompe si los dos relojes no avanzan igual. Ahora:
- La tasa se mide con el reloj del autopiloto, y "dejaron de llegar" se decide con el reloj de pared, sin depender de la sincronía.
- Al arrancar, el script imprime `Relojes: camara/autopiloto = ...`. Si se aleja más de 10 % de 1, no vuela: cada imagen quedaría emparejada con una posición equivocada del dron. En simulación, eso pasa si se reinicia SITL sin reiniciar Gazebo. Solución: cerrar los dos y abrir primero Gazebo y luego SITL.

### 11.5 Etapa B con el ruido del F450 en Gazebo (4 nov 2026, 3 corridas × 0.1/0.2/0.3 Hz)

Salida `actitud` (GUIDED_NOGPS), `--ruido-f450`, relojes sincronizados (desfase telemetría–verdad < 0.2 s en todas). Error de la altura usada contra la verdad de Gazebo: 0.5–2.5 cm (sd) con `vz` y 4–13 cm con `global`, como en el F450.

| Altura del dron | Aterrizajes | Abortos | Error de altura (RMS, mediana) | \|v_rel\| mediana / máx. | Contactos con la plataforma bajando | Tiempo mediano / máx. |
|---|---|---|---|---|---|---|
| **Integral de `vz`** | 9/9 | 0 | **4.2 cm** (2.4–4.7) | 0.43 / 0.48 m/s | 1 (−0.03 m/s) | 11.7 / 19.5 s |
| `relative_alt` (barómetro) | 9/9 | 6 (en 3 corridas) | 9.4 cm (6.5–14.6) | 0.48 / **0.55** m/s | 2 (−0.14 y −0.16 m/s) | 13.7 / 26.7 s |

Las 18 cumplen el criterio (e_xy ≤ 2.1 cm, |v_rel| ≤ 0.6 m/s), pero con el barómetro el margen casi desaparece: el error de altura es 2.2 veces mayor, hubo abortos y el peor contacto quedó a 0.05 m/s del límite. Con el barómetro, la espera de sincronía es más corta (mediana 1.5 s contra 3.5 s), porque el ruido simula subidas de la plataforma que no existen. Es el mismo resultado de la prueba offline (`real/LEEME_REAL.md`, 2.1). **Queda confirmada `"fuente_z": "vz"` para el dron real.**

### 11.6 Retraso de MAVProxy por UART en el F450 (10 nov 2026)

Desde el 9 nov la Pi habla con el Pixhawk por UART a través de MAVProxy. Carlos midió que la telemetría llega en ráfagas: mediana 2–5 ms, p95 160–180 ms, máximo ~300 ms (`real/LEEME_REAL.md`, 2.4).

- `--retraso-f450` (solo simulación, Gazebo y `prueba_offline.py`): retiene la telemetría como MAVProxy. Modelo: retenciones de 0.10–0.30 s, en promedio 1.2 por segundo, que dan mediana 4 ms, p95 ~167 ms y máximo 300 ms. Es algo más pesimista que lo medido.
- **Cambios en el control:**
  - X-Y se actualiza en cuanto llega la imagen;
  - la altura de la plataforma espera la telemetría del instante de la foto (`--espera-tel`, 0.4 s);
  - el límite de telemetría vieja pasó de 0.3 a 0.5 s (`--t-tel-max`).
- **Offline** (`resultados_offline/retraso_mavproxy_f450.txt`): 30/30 aterrizajes; las diferencias de altura entre condiciones quedaron dentro de la variación entre corridas. Antes del cambio de límite, 3 de 10 corridas con retraso abortaban por "telemetría de 0.31 s".

Gazebo (etapa B3), con el ruido de altura y el retraso del F450 juntos:
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --salida actitud --estimador armonico --freq 0.3 --sync \
    --fuente-z vz --ruido-f450 --retraso-f450 --tasa-min 20 --al-tocar desarmar --etiqueta "B3 vz 0.3"
```

### 11.7 Vuelos del F450 (entrega 3 de Carlos, 10–11 nov): respuesta de actitud, detección y monitor de altura (12 nov 2026)

Detalle en `real/LEEME_REAL.md`, 2.5. Herramienta nueva: `tools/analizar_vuelo_f450.py`. Recibe las sesiones del grabador y, opcionalmente, los `hover_*.csv`, y da:
- respuesta de actitud;
- vibración, y el monitor de altura repetido sobre la sesión;
- detección del pad y prueba de la orientación de la cámara;
- ganancias para la planta medida.

Salida en `resultados_offline/analisis_vuelos_f450_12nov.txt`.

- **Planta horizontal medida:** del comando del script a la actitud, retardo 0.10–0.18 s y τ 0.15–0.27 s. En `prueba_offline.py` es `--actitud-f450` (0.13 s + τ 0.20 s; antes 0.04 s + 0.25 s). Con la visión, T ≈ 0.17 s.
- **Ganancias:**
  - el defecto (ωn 0.8, ζ 1.0) tiene 43° de margen de fase;
  - Kp 2.0 / Kd 1.5 (las de `hover_1m.py` del 11 nov) tiene 16°. Offline, en 6 de 8 corridas oscila en X-Y a ~0.4 Hz y no aterriza en 90 s;
  - ωn 0.75 / ζ 0.8 no mejoró de forma clara.
  Se deja el defecto.
- **Pérdidas de detección:** con el pad en la imagen, el F450 detecta el 95 % de los cuadros. `--perdida-det FRAC` / `--perdida-f450` las simulan en ráfagas, en Gazebo y offline. Con 50 % de pérdidas aterrizó 3/3: el filtro de Kalman sostiene la estimación.
- **Monitor de altura** (fallo del EKF por vibración del 10 nov): compara la subida del EKF con la del barómetro, el clipping, la varianza vertical del EKF y la velocidad aparente de la plataforma vista por la cámara.
  - En las sesiones reales: 0 alarmas sobre espuma; alarma a 0–1.7 s del despegue con el montaje rígido.
  - Offline: 0 falsas alarmas en 43 corridas; con `--falla-vz`, detección ~1 s después del inicio de la falla.
  - En simulación también funciona: SITL publica SCALED_PRESSURE, VIBRATION y EKF_STATUS_REPORT.
- **Offline** (`resultados_offline/actitud_f450_12nov.txt`, 4 corridas por celda):
  - con la planta del F450 y el defecto: 16/16 aterrizajes, |v_rel| ≤ 0.49 m/s;
  - e_xy ≤ 5 cm solo en 9/16 (mediana 3–7 cm por celda, máximo 10 cm). La precisión horizontal al tocar es el punto débil con esta planta;
  - el modelo de actitud anterior daba 6/8 dentro de 5 cm.

Gazebo (etapa B4), con todo lo del F450:
```bash
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --salida actitud --estimador armonico --freq 0.3 --sync \
    --fuente-z vz --ruido-f450 --retraso-f450 --perdida-f450 --tasa-min 20 --al-tocar desarmar --etiqueta "B4 0.3"
```
La respuesta de actitud del Iris en SITL sigue sin ser la del F450: en Gazebo se prueba la lógica, no las ganancias.

### 11.8 Hover y aterrizaje reales del F450 (entrega 4, vuelos del 12 nov) y cambios del 13 nov

Detalle en `real/LEEME_REAL.md`, 2.6. Resultados en `resultados_offline/perturbacion_f450_13nov.txt` y `analisis_vuelos_f450_13nov.txt`.

- **El dron real voló 72 s y aterrizó con Kp 2.0 / Kd 1.5** (script de Carlos, pad quieto): error radial de 6.6 cm de mediana. La sección 11.7 predecía que con esas ganancias no aterrizaría; el lazo sí es poco amortiguado (vaivén de ~0.45 Hz), pero la amplitud real es mucho menor que la simulada.
- **Perturbación horizontal medida**, que la simulación no tenía: sesgo de ~0.064 m/s² por eje, perturbación de ~0.10 m/s² e inclinación 1.2 veces la pedida. En `prueba_offline.py` es `--perturbacion-f450`.
- **Con eso, la configuración anterior de la salida actitud no sirve:** offline aterrizó 1 de 8 veces (pad perdido).
- **Defecto nuevo de la salida actitud:**
  - ωn 1.0, ζ 0.9 con integral (`--ki-xy 0.3`);
  - `--q-xy 0.5`;
  - descenso solo con el dron centrado para su altura (`--k-radio 0.25`);
  - espera de sincronía a 0.40 m (`--h-commit`);
  - alineación de 8 cm durante 0.5 s;
  - con el pad perdido, nivelado con el trim aprendido.
  Las otras salidas (`velacc`, etc.) no cambian.
- **Offline con la perturbación:** 7 de 8 aterrizajes, |v_rel| ≤ 0.45 m/s, error al tocar de 3 a 13 cm (3 de 7 dentro de 5 cm).
- **Sin probar todavía en Gazebo.** El Iris de SITL no tiene esa perturbación, así que Gazebo sirve para comprobar que la lógica nueva no rompe nada (etapa B4 de 11.7, sin opciones extra).

### 11.9 El F450 en Gazebo: modelo, parámetros reales, cámara con distorsión y perturbación (13 nov 2026)

**Sin probar en Gazebo.** Estos archivos se generaron y se revisaron fuera de Gazebo (estructura del SDF, cuentas de empuje e inercia, y la conversión de la cámara con imágenes sintéticas). El mundo anterior (`plataforma_oscilatoria.sdf`, Iris) sigue igual y sirve de respaldo.

**Qué hay de nuevo**

| Pieza | Archivo | Qué hace |
|---|---|---|
| Modelo del F450 | `models/f450_base`, `models/f450_downcam` | Copia del Iris que ya funcionaba, con masa, inercia, brazos, patas, motores y cámara del F450 |
| Mundo | `worlds/plataforma_f450.sdf` | El mismo mundo con el F450 en vez del Iris |
| Parámetros reales | `sitl/f450_sitl.parm` | 115 parámetros del Pixhawk (12 nov): `ATC_*`, `PSC_*`, motores, velocidades, `GUID_*` |
| Cámara real | `--modelo f450` | Convierte la imagen ideal de Gazebo en la de la OV9281 con su calibración |
| Perturbación | `--perturbacion-f450` | Suma a la actitud mandada el sesgo y la perturbación medidos en el hover real |

**De dónde salen los números del modelo** (detalle en `tools/generar_modelo_f450.py`)
- **Masa 1.10 kg: estimada por componentes, provisional.** Al pesar el dron se cambia `MASA` en ese script y se regenera.
- **Inercia y retraso de motor: ajustados a los vuelos.** Un modelo del lazo de actitud de ArduPilot con las ganancias reales reproduce la respuesta medida (objetivo → actitud, sesión 045) con una relación par/inercia de 110 1/s² y un retraso de motor de 0.04 s:

  | Frecuencia | 0.4 Hz | 1.2 Hz | 2.0 Hz | 3.1 Hz | 3.9 Hz |
  |---|---|---|---|---|---|
  | Ganancia medida (roll) | 1.10 | 1.32 | 1.30 | 1.16 | 0.84 |
  | Ganancia del modelo | 1.08 | 1.40 | 1.45 | 1.14 | 0.90 |
  | Fase medida (roll) | +7° | −17° | −53° | −89° | −110° |
  | Fase del modelo | 0° | −21° | −51° | −91° | −112° |

  Con la masa estimada eso da Ixx = Iyy = 0.0150 kg·m². El Iris es unas 2.5 veces más ágil que eso con las mismas ganancias.
- **Motores:** el modelo flota a 1705 µs, lo que manda ArduPilot con `MOT_THST_HOVER` 0.5245 (medido: 1712 µs).
- **Geometría:** patas a 0.157 m y lente a 0.10 m bajo el Pixhawk (lente a 0.057 m del pad al tocar); arriba de la imagen hacia la cola.

**Cámara.** La cámara real ve 68° × 41° por su distorsión de barril; la ideal que usábamos, 59° × 39°. En la simulación del F450 el pad ya sale de la imagen donde saldría en el dron. Probado con imágenes sintéticas de 0.10 a 1.6 m: error de posición menor de 5 mm, 1.8 ms por cuadro. La imagen de Gazebo pasa a 1440 × 990, así que el RTF puede bajar; si baja mucho, poner `update_rate` 30 en `models/f450_downcam/model.sdf`.

**Perturbación.** `--perturbacion-f450` (solo salida actitud) inclina el dron simulado lo que equivale al sesgo de 0.064 m/s² por eje y a la perturbación de 0.10 m/s² medidos en el hover del 12 nov. El script no la conoce: la ve por la cámara, como en el dron.

**Cómo correrlo** (terminales 2 y 4 igual que en la sección de ejecución)
```bash
# 1. Gazebo con el F450
gz sim -v4 -r plataforma_f450.sdf --render-engine ogre

# 3. SITL con los parametros reales. La primera vez:
cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console \
    -w --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_sitl.parm
#    Cerrar y volver a lanzar SIN -w y SIN --add-param-file. Luego, como siempre:
#    mode guided / arm throttle / takeoff 2 / position 1.5 0 0 / mode GUIDED_NOGPS

# 4. (opcional) ver la camara ya convertida
/usr/bin/python3 ~/dron_f450/simulacion/scripts/ver_camara.py --modelo f450

# 5. Aterrizaje con todo lo medido en el F450
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --modelo f450 --salida actitud --estimador armonico \
    --freq 0.3 --sync --fuente-z vz --ruido-f450 --retraso-f450 --perdida-f450 --perturbacion-f450 \
    --tasa-min 20 --al-tocar desarmar --etiqueta "F450 0.3"
```

**Comprobaciones la primera vez** (en este orden; si una falla, mandar la salida de Gazebo y de SITL)
1. Gazebo abre el mundo sin errores en rojo y el dron queda apoyado en el piso, quieto.
2. Despega y se mantiene a 2 m sin oscilar. En MAVProxy, `param show MOT_THST_HOVER` debe quedar cerca de 0.52 tras ~30 s de hover.
3. `ver_camara.py --modelo f450` muestra el pad y lo detecta. Con el dron sobre el pad, mandar `position 0.3 0 0` (30 cm hacia adelante): "adelante" debe bajar unos 0.3 m. Si sube, la cámara del modelo quedó al revés.
4. Una corrida de aterrizaje sin `--perturbacion-f450`, y luego con ella.

**Para volver al Iris:** mundo `plataforma_oscilatoria.sdf`, scripts sin `--modelo`, y SITL lanzado una vez con `-w` (borra los parámetros del F450); después `param set FRAME_CLASS 1`, `param set FRAME_TYPE 1` y reiniciar.

**Lo que este modelo todavía no tiene:** efecto suelo, el contacto real de las patas, y la batería (el empuje no baja con el voltaje).

### 11.10 Paso a WSL2 y versiones de Python fijadas (16 nov 2026)

Entorno en WSL2 (Ubuntu 22.04, Gazebo 8.15.0, SITL Copter-4.7.1). Comprobaciones 1–3 de 11.9 hechas en headless: el plugin carga, la cámara publica 1440×990 a 60 Hz simulados, hover estable a 2 m (`MOT_THST_HOVER` bajó de 0.5245 a 0.490 en ~45 s), ID 1 detectado en el 100 % de los cuadros a 1.5 m y orientación correcta (`adelante` −0.31 m al avanzar 0.3 m). Con Ogre 1 y con `--render-engine ogre2` se detecta igual.

**Comprobación 4 (16 nov, 0.3 Hz, salida actitud, `--fuente-z vz --ruido-f450 --retraso-f450 --perdida-f450`, 1 corrida cada una):**

| Corrida | Resultado | e_xy (verdad) | v_rel | t | Abortos | RMS altura | vz plataforma al tocar |
|---|---|---|---|---|---|---|---|
| Sin `--perturbacion-f450` | aterrizó | 0.1 cm | −0.39 m/s | 9.1 s | 0 | 9.3 cm | −0.23 m/s |
| Con `--perturbacion-f450` | aterrizó | 3.2 cm | −0.43 m/s | 23.9 s | 2 (pad perdido 0.5 s con el ID 2) | 12.4 cm | −0.24 m/s |

Las dos dentro de criterio. **Para revisar:** en las dos la plataforma iba bajando a casi su velocidad máxima al tocar (en Gazebo con el Iris: 0 de 28 y 2 de 18, mediana +0.08 m/s), aunque el compromiso empezó con la plataforma subiendo; del compromiso al contacto pasaron ~1.9 s. Con 2 corridas no es concluyente.

Problemas encontrados:
- **Carrera en el arranque del script** (también en el dron real: `config_dron.json` usa `"fuente_z": "vz"`). Con `--fuente-z` explícito, `elegir_fuente()` no espera y el chequeo de relojes toma `tb0` antes del primer ATTITUDE → `No llega ATTITUDE del autopiloto. No vuelo asi.` (3 de 3 arranques en WSL2). Las corridas de arriba usaron un envoltorio de prueba que espera el primer ATTITUDE (0.05 s). **Corregido el 16 nov:** `Aterrizaje.correr()` espera hasta 5 s el primer ATTITUDE antes del chequeo; si no llega, el chequeo lo reporta igual que antes. En Gazebo + SITL: 3 de 3 arranques correctos (relojes 0.996–1.007). Regresión offline antes/después (no pasa por ese código: `VehiculoMock` no tiene `tasa()`), D1 0.2/0.3 Hz × 4 y `velacc` 0.3 Hz × 2: aterrizajes 6/8 → 7/8 y 2/2 → 2/2; dentro de criterio con e_xy ≤ 10 cm: 5/8 → 7/8 y 2/2 → 2/2 (con 5 cm, el deseable: 2/8 → 2/8). Las fallas son solo pad perdido (2 → 1) y una con e_xy 15.9 cm; ninguna por |v_rel| ni por tiempo. Diferencias de corrida a corrida: la prueba offline no es determinista. Ojo: `comparar_resumen.py` usa 5 cm por defecto; para el criterio de 10 cm, `--exy 0.10`. Logs en `logs_offline/regresion_16nov_antes|despues/`. En la regresión offline, las corridas con salida actitud a 0.3 Hz también tocaron con la plataforma bajando (−0.17 a −0.23 m/s), así que lo de la tabla de arriba viene de la lógica nueva, no del modelo de Gazebo.

**Por qué toca con la plataforma bajando (análisis del 16 nov).** `--sync` (modo subida, `--sync-nivel 0.25`) empieza el compromiso a ~330° en todas las corridas (0° = cruce de la media subiendo, 90° = cresta), como se diseñó. Ese nivel se calibró en 7.3 para un compromiso de ~0.7 s (0.20 m a 0.35 m/s). Con la salida actitud, `--h-commit` pasó a 0.40 m (11.8) y el compromiso dura el doble: 1.5–2.0 s en los logs (`velacc`: 0.9–1.2 s). El contacto cae ~360°·f·T después del inicio: a 0.3 Hz son ~200° → contacto a 165–225°, plataforma bajando a −0.17/−0.24 m/s. A 0.2 Hz son ~115° → contacto en la cresta (80–140°), por eso ahí no se ve. El dron real usa la misma lógica (`aterrizaje_real.py`: `--salida actitud --sync` con los valores por defecto).

Barrido de fase offline (salida actitud, todo lo del F450, 0.3 Hz, 2 corridas por fase, compromiso forzado en la fase; logs en `logs_offline/barrido_fase_actitud_16nov/`):

| Inicio del compromiso | 0° | 45° | 90° | 135° | 180° | 225° | 270° | 315° |
|---|---|---|---|---|---|---|---|---|
| \|v_rel\| [m/s] | 0.40–0.41 | 0.50–0.52 | 0.57–0.58 | **0.62–0.64** | **0.63–0.64** | 0.49–0.54 | 0.32 | **0.19–0.24** |
| Fase del contacto | ~200° | ~225° | ~245° | ~285° | 280–315° | ~330° | ~40° | ~120° |

Que la plataforma baje al tocar no es en sí lo malo (el mejor caso, 315°, toca a ~120° con −0.12 m/s): el criterio es |v_rel|. Lo que importa es que 330° queda en la pendiente entre 315° (0.2 m/s) y 0° (0.4 m/s), por eso |v_rel| sale 0.32–0.43 en vez de ~0.2, y un retraso de 30–45° más lo acerca al límite de 0.6. **`--sync-nivel 0.15` contra 0.25** (offline, salida actitud, todo lo del F450, 6 corridas por celda con semillas pareadas; éxito = aterrizó, e_xy ≤ 10 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s; logs en `logs_offline/sync_nivel_16nov/`):

| f | nivel | Inicio del compromiso | Contacto (fase) | \|v_rel\| med / máx | Aterrizajes | Éxito (10 cm) | Éxito (5 cm) | Fallas |
|---|---|---|---|---|---|---|---|---|
| 0.1 Hz | 0.25 | 326–335° | 23–26° | 0.46 / 0.47 | 3/6 | 2/6 (10–70 %) | 0/6 | pad perdido 2, tiempo 1, e_xy 14.3 |
| 0.1 Hz | 0.15 | 314–319° | 6–11° | 0.46 / 0.48 | 4/6 | 2/6 (10–70 %) | 0/6 | pad perdido 1, tiempo 1, e_xy 13.2 y 14.3 |
| 0.2 Hz | 0.25 | 330–334° | 73–95° | 0.37 / 0.39 | 6/6 | 5/6 (44–97 %) | 3/6 | e_xy 17.7 |
| 0.2 Hz | 0.15 | 315–320° | 55–74° | 0.40 / 0.42 | 6/6 | 5/6 (44–97 %) | 2/6 | e_xy 17.4 |
| 0.3 Hz | 0.25 | 327–344° | 183–196° | 0.33 / 0.39 | 6/6 | 6/6 (61–100 %) | 2/6 | — |
| 0.3 Hz | 0.15 | 314–318° (2 de 6 a 336–344°) | 151–194° | 0.30 / 0.39 | 6/6 | 3/6 (19–81 %) | 2/6 | e_xy 10.1, 10.6, 12.2 |

0.15 no es mejor o igual en las tres frecuencias: a 0.2 Hz |v_rel| empeora en 5 de 6 pares (0.37 → 0.40); a 0.3 Hz mejora ~0.05 m/s en los 4 pares que cambiaron, pero 3 quedaron con e_xy de 10–12 cm (con 6 corridas no se distingue del azar). Se queda 0.25 y no se corrió en Gazebo. Como predice el análisis de arriba, un nivel fijo (una fase) no compensa un retraso fijo en tiempo: el óptimo depende de la frecuencia. **A 0.1 Hz la salida actitud falla en las dos condiciones** (2/6 dentro de criterio: pad perdido, tiempo > 90 s y e_xy de 13–14 cm); hay que revisarlo antes de la campaña B4.

**Por qué falla la salida actitud a 0.1 Hz (análisis del 16 nov).** No es el control horizontal ni la altura: la amplitud del error X-Y es la misma a 0.1 y 0.3 Hz (10–17 cm) y la altura sigue a la verdad con < 1 cm. Es el tiempo que el dron pasa esperando la sincronía a `--h-commit` 0.40 m:
- La espera dura hasta un periodo (≤ 10 s a 0.1 Hz, ≤ 3.3 s a 0.3 Hz) y **vuelve a empezar de cero tras cada aborto** (`SincroContacto.empezar` busca otra vez una cresta y un valle).
- Durante la espera, la perturbación del F450 lleva e_xy por encima de `--abort-tol` (12 cm) a un ritmo parecido en las tres frecuencias (0.12–0.24 abortos por segundo de espera). A 0.1 Hz, 18 de 22 abortos ocurrieron esperando la sincronía; la espera fue 76 de los 122 s de descenso. La corrida que agotó los 90 s abortó 12 veces.
- A 0.40 m el pad está cerca del borde de la imagen (41° vertical): con e_xy de 9–13 cm se pierde. Con la salida actitud y sin pad, el dron se nivela con el trim pero **se desplazó 2.7 y 3.7 m en 8 s** (verdad del simulador) y no lo recuperó (las 2 corridas `pad_perdido`).
- Las que aterrizaron fuera de criterio tocaron con e_xy de 10–14 cm: el mismo error horizontal.

Comprobación: las mismas 6 semillas a 0.1 Hz **sin** `--perturbacion-f450`: 6/6 dentro de criterio, 0 abortos, aun con esperas de hasta 9 s (`logs_offline/diag_01hz_sinpert_16nov/`). Corridas con `--verbose` en `logs_offline/diag_01hz_16nov/`. El dron real usa la misma lógica. Pendiente de decidir (cambia la lógica de control): no reiniciar la sincronía tras un aborto, esperar más alto o con el tiempo del siguiente valle calculado con la frecuencia del estimador, mejorar la retención horizontal, y revisar por qué el nivelado con trim no retiene la posición sin pad.
- **`--add-param-file` no deja todos los parámetros en la EEPROM.** Al relanzar sin él, `sim_vehicle.py` vuelve a cargar `gazebo-iris.parm` y 5 parámetros regresan a los del Iris: `MOT_THST_HOVER`, `MOT_PWM_MIN`/`MAX` (1000/2000 en vez de 1017/2021) y `ATC_RAT_YAW_P`/`I`. Hay que fijarlos una vez con `param set` (o `param load ~/dron_f450/simulacion/sitl/f450_sitl.parm` en MAVProxy); así sí persisten.
- `MOT_THST_HOVER` aprendido en SITL: 0.489 (real 0.5245): el modelo flota con ~7 % menos empuje. Coherente con la masa provisional.

`install.sh` fija ahora **opencv-python 5.0.0.93** y **numpy 2.2.6**, las versiones con las que se obtuvieron los resultados de la VM (`~/requisitos_vm.txt`). Antes pedía `opencv-contrib-python<4.11` solo si el OpenCV de apt no tenía aruco, cosa que nunca pasaba. Como OpenCV 5 exige numpy ≥ 2 y la scipy 1.8 de apt no funciona con él (`scipy.signal` no importa), también instala scipy ≥ 1.13 y pandas, que usa `tools/analizar_vuelo_f450.py`. Además limita `python-dateutil` a < 3 para no alterar matplotlib. **Falta confirmar la versión de OpenCV de la Pi** (`python3 -c "import cv2; print(cv2.__version__)"`). Si es 4.x, repetir la regresión offline con esa versión, porque la detección del ID 1 anidado (11.1) depende del detector ArUco.

## 12. Plataforma que se traslada en X-Y: zigzag y seguimiento (8–9 nov 2026)

### 12.1 El movimiento: zigzag simétrico

`scripts/trayectoria_xy.py` (sin Gazebo) define el recorrido; lo usan `oscilar_plataforma.py`, la prueba offline y `tools/exportar_zigzag.py`. Es la versión simétrica del boceto del 8 nov:

```
 +W/2  *-----*-----*-----*-----*      ida:    zigzag de --xy-tramos diagonales de -L/2 a +L/2
       |\   / \   / \   / \   /|      vuelta: el mismo zigzag reflejado (y -> -y), de +L/2 a -L/2
       | \ /   \ /   \ /   \ / |      extremos: tramo recto en y, igual en los dos lados
       |  X     X     X     X  |      X: cruces de ida y vuelta (y = 0)
       | / \   / \   / \   / \ |
       |/   \ /   \ /   \ /   \|      ("-----" solo marca la fila de vértices; no se recorre)
 -W/2  *-----*-----*-----*-----*
     -L/2          0          +L/2
```

- **Simétrico** respecto a los ejes X y Y. `--xy-modo ida_vuelta` recorre el zigzag de ida y regresa por el mismo camino.
- **Físicamente realizable:** cada tramo es una recta con trapecio de velocidad (acelera a `--xy-acel`, crucero a `--xy-vel`, frena) y la plataforma **se detiene en cada vértice**: la dirección cambia con velocidad cero, la aceleración está acotada y no hay saltos de posición ni de velocidad. Es lo que haría una mesa X-Y con motores a pasos moviendo los dos ejes a la vez.
- Por defecto (desde el 9 nov, con el recuadro del boceto de ~2 m): **1.60 × 0.90 m**, 4 diagonales por lado, 0.10 m/s, 0.25 m/s², avance en X de Gazebo (Este). Ciclo de 9.68 m en 101 s; cada diagonal mide 0.98 m. Arranca en el centro y va al vértice más cercano, (0, +0.45). La primera versión del 8 nov era de 60 × 30 cm (`--xy-largo 0.60 --xy-ancho 0.30`).
- **Arranque en Gazebo:** lanza la terminal 2 **después** de `position 1.5 0 0`, con el dron ya sobre el centro, y enseguida la terminal 5. Si la plataforma lleva un rato moviéndose, puede estar a 0.8 m del dron y fuera de la imagen. Otra opción es `--xy-retraso 20`: la plataforma espera 20 s en el centro.

| Opción | Por defecto | |
|---|---|---|
| `--xy zigzag` | `ninguno` | activa el movimiento horizontal |
| `--xy-modo` | `trenza` | `trenza` (boceto simétrico) o `ida_vuelta` |
| `--xy-largo`, `--xy-ancho` | 1.60, 0.90 m | largo en X y ancho pico a pico en Y (máximo ±0.95 m del centro) |
| `--xy-tramos` | 4 | diagonales por lado |
| `--xy-vel`, `--xy-acel` | 0.10 m/s, 0.25 m/s² | crucero y arranque/frenado |
| `--xy-angulo` | 0° | dirección de avance (desde +X de Gazebo hacia +Y) |
| `--xy-pausa`, `--xy-retraso` | 0 s | quieta en cada vértice; quieta al inicio |

```bash
# terminal 2: solo zigzag, o zigzag + oscilación vertical
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --amp 0 --xy zigzag
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --freq 0.2 --xy zigzag
# para construir o programar la plataforma real: vértices [mm] y perfil en CSV + figura
python3 ~/dron_f450/simulacion/tools/exportar_zigzag.py --xy-vel 0.10 --salida zigzag
```

**En Gazebo:** el modelo `oscillating_platform` tiene ahora una mesa X-Y bajo la base (cadena mundo → `riel` → `mov_x` → `carro_x` → `mov_y` → `base` → `lift` → `top`), con `JointPositionController` por fuerza en cada eje (tópicos `/plataforma/cmd_x` y `/plataforma/cmd_y`). `/plataforma/joint_state` publica `lift`, `mov_x` y `mov_y`. La base quedó 3 mm sobre el suelo para que la fricción no frene la mesa. `oscilar_plataforma.py` imprime la posición real de la mesa y avisa si el error pasa de 2 cm.

**Verificado en Gazebo Harmonic 8.10 (servidor sin GUI, 9 nov):** zigzag de 60 × 30 cm a 0.15 m/s + oscilación de 0.3 Hz durante 45 s: error de seguimiento de la mesa X-Y ≤ 0.2 mm y de `lift` ≤ 0.3 mm, sin avisos. Zigzag de 1.60 × 0.90 m a 0.15 m/s + 0.2 Hz durante 100 s: recorrido x ±0.80, y ±0.45 m, error ≤ 0.9 mm. (Solo la plataforma: el dron, SITL y la cámara no se corrieron en esa máquina.)

### 12.2 El seguimiento horizontal del dron

Hasta el 8 nov el filtro X-Y suponía la plataforma con velocidad constante (`cv`). Con el zigzag eso falla en cada vértice. Hay dos estimadores nuevos, según lo que sabe el dron de sí mismo:

**`rel` (salida `actitud`, el dron real sin GPS; por defecto con `--salida actitud`).** Estima la posición **relativa** pad − dron r, su velocidad ṙ y la aceleración de la plataforma a_p, con la aceleración del dron como **entrada conocida**:

    r̈ = a_p − a_d,   a_d = −g · R[:2, 2] / R[2, 2]   (de roll, pitch y yaw del ATTITUDE, en el instante de cada paso)

- Al llevar a_d como entrada, el filtro sabe en el acto que el dron aceleró, sin esperar a que lo muestre la cámara; la latencia de la imagen se compensa con el mismo modelo (`H = [1, −L, L²/2]` menos el efecto de la entrada en ese intervalo).
- a_p es la aceleración de la plataforma **más las perturbaciones** que la actitud no explica (arrastre aerodinámico, viento, sesgo de nivel del IMU). Su feedforward (`--k-ff-acc-xy 1`) funciona como una acción integral: sin error permanente con viento o arrastre.
- La ley es la misma de siempre, `a = Kp·r + Kd·ṙ + a_p`, que equivale a PD + feedforward de velocidad y aceleración de la plataforma.

**`ca` (salidas con posición del dron: `velacc`, `accel`, `pva`; por defecto en esas).** Posición absoluta de la plataforma con aceleración constante; el feedforward de velocidad y aceleración va a ArduPilot igual que antes.

`--estimador-xy cv` deja el comportamiento anterior, para comparar.

**Cambios en la lógica de aterrizaje** (todos los modos):

| Cambio | Por qué |
|---|---|
| El compromiso empieza solo con e_xy ≤ 6 cm y velocidad lateral relativa ≤ 0.20 m/s (`--commit-tol-xy`, `--commit-tol-vxy`); si no se cumple en 2 s a h_commit, aborta y vuelve a alinear (`--t-espera-xy`) | El compromiso no aborta y sus últimos ~15 cm son a ciegas: con la cámara del F450 (39° en vertical) el pad sale de la imagen con e_xy > ~5 cm cerca del contacto. Esperar abajo con la plataforma moviéndose acababa en pad perdido. |
| Tolerancia de aborto lateral según la altura: 12 cm por debajo de 0.30 m, +0.2 m por metro arriba, máximo 20 cm (`--abort-tol-pend`, `--abort-tol-h0`, `--abort-tol-max`) | Arriba la cámara ve más; un error transitorio en un vértice no es un riesgo y abortaba descensos que sí terminaban bien. |
| Pad perdido (con `--al-perder-pad buscar`; con `actitud` el control vuelve al piloto, sección 13): durante `--t-seguir-sin-pad` (1 s) después de `--t-nivelar` (0.3 s) sigue la predicción X-Y con la velocidad acotada a `--v-max-plat` (0.3 m/s) mientras sube a 0.3 m/s; después se nivela como desde el 3 nov | Si el dron se nivela en el acto, la plataforma se aleja: en la prueba offline del 9 nov llegó a 0.85 m y el pad no volvió. El acotamiento limita la deriva a ~0.3 m si la predicción es mala (el problema del 3 nov). |
| Al recuperar el pad tras perderlo más de 1.3 s, X-Y se reinicia con la medición | La velocidad estimada ya no vale. |
| `--q-xy-ca 3` (jerk) | Con 0.5 la aceleración de la plataforma se estimaba tarde y a la mitad en los vértices. |

Se probó y **se descartó por defecto** exigir que la plataforma lleve un tiempo sin maniobrar antes del compromiso (`--commit-t-estable`, `--commit-tol-axy`): con 0.4° de vibración de cámara el ruido de la aceleración estimada supera el umbral y la ventana no se abre (tiempo agotado en 2/3).

**Métricas nuevas** en el resumen y en `resumen.csv`: `rms_xy` / `rms_xy_real` (e_xy en descenso y compromiso), `v_rel_xy_real` (velocidad lateral relativa al contacto), `v_plat_xy_real`, `estimador_xy`. Columnas nuevas del log: `plat_vN/vE`, `plat_aN/aE` (estimado), `adN/adE` (aceleración del dron de su actitud), `gt_plat_x/y`, `gt_exy`. `graficar_log.py` y `comparar_resumen.py` las usan.

### 12.3 Ganancias horizontales y margen de fase

ωn_xy sigue en 0.8 con la salida `actitud` porque la respuesta de actitud del F450 no se ha medido. Margen de fase del lazo horizontal (PD sobre doble integrador, actitud de primer orden τ, retardo de comandos Td; con `rel` la latencia de la imagen ya no entra en Td):

| ωn_xy | Td | τ 0.15 s | τ 0.25 s | τ 0.40 s | τ 0.50 s |
|---|---|---|---|---|---|
| 0.8 | 0.05 s | 58° | 50° | 40° | 35° |
| 1.0 | 0.05 s | 54° | 45° | 34° | 29° |
| 1.2 | 0.05 s | 50° | 40° | 29° | 24° |
| 1.5 | 0.05 s | 44° | 33° | 23° | 17° |

**Recomendación:** medir τ en el vuelo estacionario (paso 4 de `real/LEEME_REAL.md`). Si τ ≤ 0.25 s, usar `--wn-xy 1.2` (≥ 40°); con la plataforma moviéndose mejora claramente el error al contacto (12.4).

### 12.4 Resultados offline (9 nov 2026)

**Zigzag de 1.60 × 0.90 m (el tamaño por defecto actual)**, 0.10 m/s + z 0.2 Hz, `--vibracion 0.4 --arrastre 0.2`: `actitud` `rel` 3/3 dentro de criterio (e_xy 0.6–2.1 cm, |v_rel| 0.37–0.41 m/s, RMS e_xy 1.8–2.9 cm, sin abortos); `velacc` `ca` 2/2 (e_xy 2.3–3.3 cm, RMS e_xy 1.7–1.9 cm). Es más fácil que el de 60 × 30 cm: con diagonales de 0.98 m hay un vértice cada ~10 s en vez de cada ~3.7 s.

La campaña completa de abajo se hizo con el **zigzag de 60 × 30 cm** del 8 nov (`--xy-largo 0.60 --xy-ancho 0.30`).

Campaña `--campana-xy --repeticiones 2 --vibracion 0.4 --arrastre 0.2` (40 corridas; salida `actitud` con `--fuente-z vz`, `--sync`, armónico con la frecuencia correcta). Cada celda: éxito (e_xy ≤ 5 cm, |v_rel| ≤ 0.6 m/s, ≤ 90 s) · RMS de e_xy real en descenso y compromiso (mediana) · abortos en total.

| Plataforma | `actitud` `rel` (ωn 0.8) | `actitud` `cv` (antes) | `actitud` `rel`, ωn 1.2 | `velacc` `ca` | `velacc` `cv` (antes) |
|---|---|---|---|---|---|
| zigzag 0.10 m/s, z quieta | 1/2 · 4.3 cm · 2 | 1/2 · 6.5 cm · 2 | 1/2 · 2.4 cm · 0 | 2/2 · 2.1 cm · 0 | 2/2 · 6.1 cm · 3 |
| zigzag 0.10 m/s + z 0.2 Hz | 2/2 · 3.6 cm · 0 | 1/2 · 6.2 cm · 9 | 2/2 · 2.7 cm · 0 | 2/2 · 2.5 cm · 0 | 2/2 · 5.8 cm · 6 |
| zigzag 0.10 m/s + z 0.3 Hz | 2/2 · 3.7 cm · 1 | 2/2 · 5.9 cm · 13 | 2/2 · 3.3 cm · 1 | 2/2 · 2.4 cm · 0 | 0/2 · 5.0 cm · 0 |
| zigzag 0.15 m/s, z quieta | 0/2 · 7.4 cm · 2 | 0/2 · 10.2 cm · 2 | 2/2 · 4.4 cm · 0 | 2/2 · 3.2 cm · 0 | 0/2 · 8.5 cm · 1 |
| **Total** | **5/8**, 5 abortos | 4/8, 26 abortos | **7/8**, 1 aborto | **8/8**, 0 abortos | 4/8, 10 abortos |

- **Los estimadores nuevos:** 20/24 contra 8/16 con `cv`; el RMS de e_xy baja de 5–10 cm a 2.1–4.4 cm (salvo `rel` con ωn 0.8 a 0.15 m/s: 7.4 cm) y casi no hay abortos (con `cv` el dron tardaba hasta 64 s en aterrizar por los abortos).
- **Todas las corridas con 0.10 m/s aterrizaron** (30/30, con cualquier estimador). Las que no cumplen el criterio tocaron fuera de los 5 cm: con los estimadores nuevos, 5.8 y 7.4 cm; con `cv`, 5.3–10.9 cm. El error crece en los últimos ~15 cm, que son a ciegas (12.2).
- **Con ωn 0.8, 0.10 m/s es el límite;** a 0.15 m/s una corrida perdió el pad. Con ωn 1.2 (si el F450 lo permite, 12.3), 0.15 m/s pasa 2/2.
- **Zigzag a 0.15 m/s + oscilación de 0.3 Hz: fuera de alcance.** 0/21 en el barrido de ajuste (7 variantes: ruido de proceso, ωn 1.0, compuertas del compromiso). Mientras espera la ventana a 20 cm, la plataforma subiendo lo acerca hasta ~7 cm; ahí la cámara ve ±5 cm, el pad sale de la imagen en un vértice y la predicción a ciegas no alcanza. Haría falta una cámara de campo más amplio o identificar el F450 y subir ωn.
- **Regresión sin movimiento X-Y** (valores por defecto nuevos, sin vibración): `velacc` 0.3 Hz 2/2 (|v_rel| 0.30, e_xy 1.6 cm); `actitud` + `vz` 0.2 Hz 2/2 (|v_rel| 0.41, e_xy 1.4–2.5 cm). Igual que antes.
- **Robustez:** sesgo de nivel del IMU de 1° en roll y pitch con el zigzag 0.10: aterrizó (e_xy 0.9 cm). Cámara tapada 1.5 s durante el seguimiento del zigzag: aterrizó 2/2 (e_xy 6.9–7.4 cm); con `--t-seguir-sin-pad 0` (como el 3 nov), 1/1 con un aborto: **no hay evidencia de que seguir la predicción 1 s mejore**; se deja porque está acotado, y `0` vuelve al comportamiento anterior. Cámara tapada 2.5 s **durante la adquisición inicial** (el dron volando a ~0.8 m/s hacia el pad): pad perdido; nivelado y sin GPS el dron sigue de largo, igual que con la lógica anterior. Con la plataforma quieta, la misma prueba aterrizó.
- **Qué no reproduce la prueba offline:** la cámara sintética no tiene ruido propio (por eso `--vibracion`), el vehículo es aproximado y el arrastre del F450 no se ha medido. Falta repetir la campaña en Gazebo + SITL (`--etiqueta` y `comparar_resumen.py`).

```bash
# Gazebo: terminal 2 y terminal 5 (salida velacc, la de SITL)
/usr/bin/python3 ~/dron_f450/simulacion/scripts/oscilar_plataforma.py --freq 0.2 --xy zigzag
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --freq 0.2 --sync --etiqueta "zz 0.10 + 0.2 | velacc ca"
# para comparar con el estimador anterior: --estimador-xy cv
# como el dron real (sección 11): --salida actitud --fuente-z vz --tasa-min 20 y GUIDED_NOGPS
```

## 13. Inicio por el piloto y devolución del control (9 nov 2026)

Para el dron real se quiere: **el piloto vuela a mano, activa la secuencia cuando quiere y, si el dron pierde el pad, el control vuelve al piloto.** Es el comportamiento por defecto con `--salida actitud` (`--al-perder-pad devolver`):

1. El script espera con el dron armado. **No arma.**
2. El piloto lleva el dron hasta tener el pad bajo él (a cualquier altura de hasta ~2.5 m) y pone **GUIDED_NOGPS con el switch de modos del radio**. Esa es la orden de inicio.
3. Si en `--t-buscar` (1.5 s) no ve el pad, se queda quieto y devuelve el control (`sin_pad`).
4. Si lo ve: sigue la plataforma y aterriza como antes (alinear → descenso → compromiso → contacto). Los abortos por error lateral o de altura siguen siendo autónomos (vuelve a alinear).
5. **Pad perdido `--t-devolver` (0.5 s) fuera del compromiso:** se queda quieto (nivelado, sin subir ni bajar; solo sube si la plataforma se le viene encima) y pone **ALT_HOLD** (`--modo-piloto`). Es el único cambio de modo que hace el script. Resultado `devuelto`.
   - **Excepción por seguridad:** si lo pierde a menos de `--h-devolver-min` (0.5 m) sobre la plataforma, primero sube nivelado a 0.3 m/s hasta esa altura (máximo 3 s). ALT_HOLD a 20 cm de una plataforma que sube y baja ±12 cm no es seguro: la plataforma alcanza al dron. Si en el camino recupera el pad, sigue solo; si no, devuelve el control al llegar. Las pérdidas cerca de la plataforma son las más frecuentes, porque ahí la cámara ve solo ±5–10 cm. `--h-devolver-min 0` devuelve en el acto a cualquier altura.
6. El script escribe el resumen del intento y **espera el siguiente**. El switch sigue en la posición de GUIDED_NOGPS: para reintentar, el piloto lo saca y lo vuelve a poner. Ctrl+C termina.
7. En cualquier momento, si el piloto cambia de modo con el radio, el intento se cancela en el acto (como antes).

En el compromiso (los últimos 20 cm) no se devuelve el control: ahí la cámara deja de ver el pad por diseño. Al contacto no desarma (`--al-tocar piloto`): el piloto desarma.

**Limitación sin GPS:** "quieto" significa altura constante y nivelado. **En horizontal el dron no se puede frenar**: conserva la velocidad que traía (siguiendo la plataforma) y el viento lo mueve. En la prueba offline derivó 22 cm en los 2 s siguientes al traspaso. El piloto debe tomar el control en cuanto vea el aviso. Con un sensor de flujo óptico se podría usar un modo que sí mantiene la posición.

**ALT_HOLD y la palanca de aceleración:** en ALT_HOLD, la palanca al centro mantiene la altura y abajo baja. Durante la secuencia autónoma ArduPilot ignora las palancas, pero al devolver el control vuelven a mandar: **mantener la aceleración al centro mientras está en GUIDED_NOGPS.**

| Opción | Por defecto | |
|---|---|---|
| `--al-perder-pad devolver / buscar` | `devolver` con `actitud`, `buscar` con las demás | `buscar` = comportamiento anterior (sigue la predicción, sube y espera el pad) |
| `--t-devolver` | 0.5 s | sin pad (fuera del compromiso) antes de devolver |
| `--t-buscar` | 1.5 s | para ver el pad después de activar la secuencia |
| `--modo-piloto` | `ALT_HOLD` | modo al devolver (`STABILIZE`, `LOITER`, `POSHOLD`, `GUIDED`, `LAND`) |
| `--un-intento` | — | termina después del primer intento (la prueba offline lo pone sola) |

**Prueba offline (9 nov):**
- **Pad tapado 2 s mientras alinea:** devolvió el control a los 0.5 s.
- **Ciclo completo:** traspaso a ALT_HOLD con el dron a 1.23 m. En 2 s mantuvo la altura (1.24 m) y derivó 22 cm. El "piloto" lo puso de nuevo sobre la plataforma y reactivó GUIDED_NOGPS: aterrizó a 3.2 cm del centro.
- **Secuencia activada sin el pad a la vista:** `sin_pad` a los 1.5 s.
- **Pérdida a 22–26 cm en el descenso:** sin la excepción de seguridad, devolvía el control ahí. Con ella, subió, recuperó el pad y aterrizó (e_xy 2 cm).
- **Sin pérdidas de pad, nada cambia:** `actitud` con el zigzag de 1.60 × 0.90 m 9/9 dentro de criterio (0.2 y 0.3 Hz, e_xy 0.4–2.4 cm); `velacc` 2/2.
- **Zigzag a 0.15 m/s + 0.2 Hz:** 3/3 `devuelto`. En dos, la secuencia arrancó con el pad a 47–57 cm del centro, en el borde de la imagen; la prueba offline arranca con la plataforma ya en movimiento y no con el dron sobre el pad, como haría el piloto. La tercera fue una pérdida real a 0.47 m. A esa velocidad el control vuelve al piloto en vez de seguir buscando.

### 13.0 Activar con el pad centrado (10 nov 2026)

En Gazebo (10 nov) una activación falló así: el dron estaba a 2.7 m, girado −50° después de moverlo con `position`. El pad estaba a 57 cm, a ~100 px del borde de la imagen, y la plataforma se alejaba a 0.1 m/s. Lo vio 0.2 s, salió de la imagen y el control volvió al piloto. La prueba offline lo reproduce: con el pad cerca del borde y alejándose, el dron no alcanza a seguirlo con o sin las mejoras. **La condición para activar es tener el pad cerca del centro de la imagen.** Cambios:

- **Mientras espera la activación,** el script imprime cada 2 s dónde ve el pad: metros adelante y a la derecha (marco del dron nivelado), qué tan lejos está del centro de la imagen y si está `CENTRADO, listo para activar` (dentro del 60 % del centro al borde, `--zona-activacion`). En SITL también da el comando para centrarlo: `position <adelante> <derecha> 0` (MAVProxy mueve en el marco del dron, relativo a donde está). En el dron real, quien vea la terminal le avisa al piloto.
- **`sin_pad` y la cancelación durante la búsqueda** ahora quedan en `resumen.csv`. Antes no dejaban log ni fila; por eso parecía que esa prueba no había funcionado.
- **Límite de inclinación por campo de visión** (salida `actitud`, alinear y descenso arriba de 0.35 m): con la cámara hacia abajo, inclinarse hacia el pad hace que la cámara mire hacia atrás y el pad se acerque al borde. Si el comando sacaría el pad de la imagen (con un margen de medio diagonal del marcador + 20 px), se reduce la inclinación en la misma dirección. `--sin-limite-campo` lo quita. En las pruebas offline no cambió ningún resultado: es una protección, no la corrección de este caso.
- **La prueba offline arranca con el dron sobre el pad** (±15 cm) cuando la plataforma se traslada, como lo haría el piloto. Con eso, 0.10 m/s + 0.2 Hz: 4/4 dentro de criterio (e_xy 0.6–3.3 cm).

### 13.1 Cómo probarlo en Gazebo + SITL (salida `actitud`)

Igual que la etapa B (sección 11), con dos cosas nuevas en MAVProxy: **`rc 3 1500`** (aceleración al centro, para que ALT_HOLD mantenga la altura al devolver el control) y la orden de inicio `mode GUIDED_NOGPS`.

```bash
# T1 y T2 (plataforma) como siempre; T3:
cd ~/ardupilot && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console -w --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_realismo.parm
#   (si avisa "Check frame class and type": param set FRAME_CLASS 1 / param set FRAME_TYPE 1 / reboot)
# T5: el script espera; no termina al devolver el control
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --salida actitud --fuente-z vz --tasa-min 20 --ruido-f450 --freq 0.2 --sync
```

En MAVProxy (T3), el papel del piloto. Hay que armar con la aceleración abajo (`rc 3 1000`; con 1500 sale `Throttle (RC3) is not neutral`) y centrarla después del despegue:
```
rc 3 1000
mode guided
arm throttle
takeoff 2.5
rc 3 1500
position 1.5 0 0
(lanzar T2, la plataforma)
(esperar en T5 "CENTRADO, listo para activar"; si no, el position que sugiere T5)
mode GUIDED_NOGPS        <- orden de inicio: la secuencia autónoma empieza
```
- **Si el script devuelve el control** (pasa a ALT_HOLD): `mode guided` y luego el `position` que sugiere T5 para centrar el pad, si lo ve. Si no lo ve, `position 0 0 -1` (sube 1 m para ver más) y después el que sugiera. Cuando T5 diga `CENTRADO`, otra vez `mode GUIDED_NOGPS`. `position` es relativo a donde está el dron y en su marco (adelante, derecha, abajo). Al moverse en GUIDED, el dron gira hacia donde va.
- **Para la prueba sin pad a la vista:** `mode guided`, `position 0 3 0` (3 m a la derecha) y `mode GUIDED_NOGPS`. A los 1.5 s, T5 dice `CONTROL DEVUELTO AL PILOTO` y aparece una fila `sin_pad` en `resumen.csv`.
- **Para probar la pérdida del pad:** en T2, `--xy-vel 0.15` o mayor (el pad se escapa en los vértices). También puedes activar la secuencia lejos de la plataforma para ver el `sin_pad`.
- **Cancelación:** cualquier `mode ...` durante la secuencia la cancela (como el switch del radio).
- **Después de aterrizar:** `disarm force`, o `--al-tocar desarmar` en T5.

## 14. Unión X-Y + F450 y preparación de la campaña final B4 (16–17 nov 2026)

Reglas de trabajo en `CLAUDE.md` ("Reglas de realismo"): toda prueba que cuenta lleva `--ruido-f450 --retraso-f450 --perdida-f450 --perturbacion-f450`, `--fuente-z vz`, el modelo F450 con su cámara real, y **el control no recibe la frecuencia de la plataforma** ni usa la verdad de Gazebo. Criterio de éxito: aterrizó, e_xy ≤ 10 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s, pose ≥ 20 Hz, con IC de Wilson al 95 %. Todo está en la rama git `union-xy` (un commit por cambio).

### 14.1 Unión de las dos ramas
La versión X-Y (8–10 nov: mesa X-Y y zigzag, estimador `rel`, compuertas X-Y del compromiso, devolución del control al piloto, activación con el pad centrado, límite por campo de visión; secciones 12–13) y la del F450 (11–16 nov: sección 11) se unieron sin perder nada de ninguna. Donde chocaban: la tolerancia de aborto lateral es la mayor de las dos reglas; sin pad, el nivelado usa la integral más el trim del estimador `rel`; si la altura del EKF no es creíble al activar, primero se devuelve el control. `real/config_dron.json` no se tocó (la copia de la rama X-Y tenía la orientación de la cámara y el puerto anteriores al 12 nov).

### 14.2 Infraestructura nueva
| Herramienta | Qué hace |
|---|---|
| `tools/prueba_offline.py --modelo f450` | Cámara sintética con la imagen ideal de Gazebo convertida con `CamaraReal` (calibración real), arriba de la imagen = cola, lente 0.10 m, patas 0.157 m. Validada: 1–5 mm de error en la posición del pad. El dron arranca sobre el pad (±15 cm), como lo activa el piloto. Un hilo de OpenCV por proceso. |
| `tools/regresion_offline.py` | 0.1/0.2/0.3 Hz × (Z sola, Z + zigzag) × 6 corridas en paralelo, con semillas pareadas entre versiones y los criterios completos. Desde el 17 nov con `--vibracion 0.6` (ver 14.4). |
| `tools/campana_gazebo.py` | Gazebo sin ventana + oscilador + SITL en tmux; verifica (y fija) los parámetros del F450; un "piloto" por MAVLink despega, centra el dron con la verdad (el control nunca la usa) y activa con GUIDED_NOGPS. Reanudable. `tools/verificar_gazebo.sh` (3 por condición) y `tools/campana_b4.sh`. |
| `tools/escalones_actitud.py` | Escalones de actitud del F450 en Gazebo (sin control ni perturbación): ganancia, retardo y τ. Sirve igual para logs del dron real. |

### 14.3 Cambios de control y evidencia (offline, 36 corridas por versión)
| Cambio (commit) | Por qué | Regresión |
|---|---|---|
| Predicción vertical acotada sin pad y contacto por tiempo | Con `ca` (sin frecuencia), en el compromiso a ciegas la altura estimada llegaba a 1500 m con el dron apoyado; el contacto no se reconocía | 21 → 24/36 |
| Pad perdido según la última imagen con detección | La medición completa espera la telemetría (hasta 0.4 s): con el retraso de MAVProxy se devolvía el control con el pad a la vista | 25 → 29/36 |
| Aceleración X-Y de la plataforma acotada y trim promediado sin mediciones | Un cambio de ID dio 1.1 m/s² y, a ciegas en el compromiso, el dron tocó a 59 cm | 29 → 29/36; peor e_xy 59 → 11 cm |
| 1 s subiendo nivelado para recuperar el pad antes de devolver el control (`--t-recuperar`) | 7 de 7 pérdidas con el pad en el borde de la imagen corta | 29 → 31/36 |
| Estimador vertical `auto`: armónico con la frecuencia medida en línea (`EstimadorFase`) | Con `ca` el dron seguía mal la altura (12 cm a 0.3 Hz) | 31 → 33/36 |
| Sincronía por fase (`--sync-modo fase`): espera a 0.80 m y planea la bajada con el periodo y la fase medidos | La espera a 0.40 m duraba hasta un periodo cerca del borde de la imagen; el contacto caía a ~190° a 0.3 Hz | 33/36, \|v_rel\| 0.20–0.39 (antes 0.32–0.47) |
| Respaldo de la sincronía por tiempo total; aborto lateral temprano en el compromiso (> 0.20 m, 7 cm) | Una espera de 71 s; el error crecía de 4 a 14 cm en el compromiso | 34/36 |
| Valores por defecto: `--estimador auto`, `--sync-modo fase` (también en el dron real) | — | 34/36 |
| Tolerancia del chequeo de relojes con el retraso de MAVProxy | Con 0.1 fija, Gazebo daba 1.12 y el script no volaba (también pasaría en el dron) | — |
| Ruido X-Y del doble con la salida actitud (`--r-xy-escala 2`) | Con el ruido de Gazebo el filtro perseguía el ruido | 11 → 30/36 (con `--vibracion 0.6`) |
| Sincronía con ventana de ±60° y arranque con el dron centrado (`--fase-ventana`) | Una sola oportunidad por periodo (10 s a 0.1 Hz) | 30 → 28/36 (empate) |

**Probados y descartados:** `--sync-nivel 0.15` (no mejora en las tres frecuencias, sección 11.10); verificación de la altura del EKF siguiendo al pad (`--t-verif`, 30 → 23/36, revertido); la mitad del feedforward de aceleración X-Y (29/36); sin integral X-Y (2/6 en el cribado).

**Ganancias horizontales sin cambio** (ωn 1.0, ζ 0.9, Ki 0.3): margen de fase 32.5° con la planta medida del F450 (retardo 0.13 s + visión = 0.17 s, τ 0.20 s, inclinación ×1.2); ωn 1.1 daría 28.9° (< 30°). No hubo cambios en el procesamiento de visión ni en parámetros del modelo.

### 14.4 Gazebo frente a la prueba offline, y el límite de la perturbación
- **Verificación en Gazebo (3 por condición, 6 condiciones):** antes de `--r-xy-escala 2` 8/17, con ella 5/18, con la ventana de fase 6/18. Los aterrizajes que se completan cumplen con margen (e_xy ≤ 9 cm, |v_rel| ≤ 0.39 m/s); las fallas son `devuelto` (pad perdido) y tiempo agotado tras abortos laterales: el dron deriva ±10–25 cm.
- **La prueba offline era optimista:** su cámara casi no tiene ruido; con `--vibracion 0.6` (ajuste a Gazebo, no una medición del F450) reproduce la dispersión de la aceleración estimada (0.28–0.32 m/s²) y el e_xy (10–12 cm) de Gazebo, pero aun así da 28–30/36 contra 5–6/18: no predice bien Gazebo.
- **El modelo de actitud de Gazebo no es la causa** (escalones, `logs/escalones_17nov`): inclinación medida/pedida 1.03, retardo 0.13 s, τ 0.13 s, aceleración/(g tan pedido) 1.02. Es algo más fácil que el F450 real.
- **La perturbación es el límite:** sin `--perturbacion-f450` (solo diagnóstico, `logs/diag_sinpert`), 6/6 con e_xy ≤ 3.4 cm, RMS lateral 1.5–3 cm y 1 aborto, en las dos condiciones que con perturbación dan 0–1/3. Con 0.10 m/s² (1 s) y ωn 1.0 el error es del orden de a/ωn² ≈ 10 cm; subir ωn no cumple el margen de 30° con la planta medida.
- **Inconsistencia en los datos medidos:** el 12 nov el F450 voló estable con Kp 2.0 / Kd 1.5, que con la planta medida tiene solo 15° de margen, y la perturbación de 0.10 m/s² se obtuvo ajustando un modelo lineal a ese mismo vuelo. Planta y perturbación parecen pesimistas. **Mediciones del dron real que lo resolverían:** (1) escalones de actitud en hover (retardo, τ y el factor ×1.2; con la planta de Gazebo, ωn 1.2–1.4 tendría 30–36°); (2) hover de 60 s sobre el pad quieto con `aterrizaje_real.py` observando, para medir la perturbación horizontal directamente.

### 14.5 Campaña B4
Principal: Z senoidal + zigzag, 20 por frecuencia; referencia: Z sola, 10 por frecuencia; diagnóstico sin perturbación (no cuenta): Z + zigzag, 10 por frecuencia. `tools/campana_b4.sh`, logs en `logs/B4/` y `logs/B4_diag_sin_perturbacion/`. Resultados en `resultados_offline/campana_B4_resumen.md`.

**Resultados (17 nov, 120 aterrizajes, detalle en `resultados_offline/campana_B4_resumen.md`):**

| Campaña | 0.1 Hz | 0.2 Hz | 0.3 Hz | Total (IC95) |
|---|---|---|---|---|
| Principal: Z + zigzag (20 por f) | 8/20 | 12/20 | 8/20 | **28/60, 47 % (35–59 %)** |
| Referencia: Z sola (10 por f) | 6/10 | 3/10 | 5/10 | **14/30, 47 % (30–64 %)** |
| Diagnóstico sin perturbación (no cuenta) | 9/10 | 9/10 | 10/10 | 28/30, 93 % (79–98 %) |

42 de los 43 aterrizajes con perturbación tocaron a ≤ 9.5 cm (uno a 13 cm), con |v_rel| ≤ 0.51 m/s. Las fallas son de completar el aterrizaje: 22 por tiempo y 25 por pad perdido (todas en la alineación; error lateral real al perderlo de 8–38 cm, mediana 22 cm, en las 23 corridas con ese dato). La causa probable es la perturbación horizontal medida contra el lazo limitado por el margen de fase (14.4): sin ella, 93 %. Para pasar el criterio hace falta medir en el F450 real la respuesta de actitud y la perturbación (14.4).

## 15. Paquete para el F450 real (rama `vuelo-real`, 19 nov 2026)

El programa pasa al dron: Carlos y su Claude lo integran, lo prueban y se encargan de la seguridad. Esta rama
(desde `union-xy`) solo prepara lo necesario para la Raspberry Pi 5; **no cambia ningún valor por defecto del
control ni de `config_dron.json`**. Nota: `revision-paper` no entra; sus cambios de código (`--px-ref-z`, por
defecto 0, y `--semilla`) no tienen efecto con los valores por defecto.

- **`paquete_pi/`**: `README.md` para Carlos (qué es, en qué difiere de su control, módulos, interfaz del detector
  para el pad con anillo, instalación, lanzamiento, requisitos del Pixhawk, análisis, cambios, limitaciones),
  `instalar_pi.sh` y `requisitos_{trixie,bookworm}.txt` (versiones y hashes fijos), `analisis/` (copia de logs,
  análisis encadenado, referencia de la simulación). `tools/empaquetar_pi.sh <destino>` arma la entrega con
  `pi/` (solo lo que corre en el dron) y `pc/`.
- **Lanzador** (`real/aterrizaje_real.py`): rechaza toda opción de solo simulación revisando su valor final
  (argparse aceptaba `--pert` por `--perturbacion-f450`), comprueba que no hay verdad de terreno ni
  perturbaciones en el enlace y copia la consola a `logs_real/consola_<fecha>.txt`. Prueba sin hardware:
  `tools/probar_lanzador_real.py` (también confirma que los valores de control son los de la simulación con
  la salida actitud).
- **`real/verificar_instalacion.py`**: versiones, API de ArUco, autoprueba del detector con el pad anidado y cámara.
- **Versiones en la Pi:** con Raspberry Pi OS Trixie, las mismas que la simulación (OpenCV 5.0.0, numpy 2.2.6,
  pymavlink 2.4.50). Con Bookworm, `python3-picamera2` de apt está compilado contra numpy 1.24 y OpenCV 5 exige
  numpy ≥ 2: se usa OpenCV 4.10.0.84. `tools/comparar_aruco_versiones.py` (168 imágenes sintéticas de la cámara
  del F450, `resultados_offline/aruco_versiones_19nov.txt`): 4.10 detecta igual que 5.0 (5 imágenes con otro ID
  entre 0.3 y 0.6 m, ≤ 1.2 mm); el OpenCV 4.6 de apt (API anterior a 4.7) cambia de ID 1 a ID 2 más abajo
  (13 imágenes, ≤ 2.7 mm) y no se usa.
- **Análisis después del vuelo:** `tools/comparar_vuelo_sim.py` calcula con la misma receta, para el vuelo y para
  los logs de B4, la respuesta de actitud (comando → actitud y margen de fase con esa planta), la perturbación
  horizontal compensada (a_plataforma + integral), la detección, las latencias y, si hubo aterrizaje, e_xy y
  |v_rel| estimados. Referencia: `paquete_pi/analisis/referencia_simulacion.json`. `--exportar-hover` deja los
  logs en el formato de los `hover_*.csv` de Carlos para `tools/analizar_vuelo_f450.py --hover`.

## 16. Aterrizaje en tiempo real y pad con anillo en la prueba offline (23 nov 2026)

Pedido del profesor: el oleaje real (una lancha) no es periódico; el control debe actuar sobre el movimiento
medido, sin identificar frecuencia ni fase. Detalle del modo en `dron_real_prueba/README.md`, sección 9.

**Archivos nuevos o cambiados** (ninguno de `aterrizaje_pd_ff.py`, que es idéntico al de la Pi):
- `scripts/aterrizaje_tiempo_real.py` (copia exacta de `dron_real_prueba/pi/scripts/`): capa que subclasea
  `Aterrizaje`. Con `--sync-modo tiempo_real` (o `--tiempo-real`): Kalman Singer en Z (nunca armónico), bajada
  continua siguiendo la altura relativa, ventana de contacto evaluada en cada ciclo con la v_rel prevista,
  compromiso a 0.25 m/s, columnas `rt_*` en el CSV y en `resumen.csv`. Sin esa opción la clase es la original.
  Gazebo: `/usr/bin/python3 scripts/aterrizaje_tiempo_real.py <opciones de siempre> --sync-modo tiempo_real`.
- `tools/prueba_offline.py`: instala la capa (no cambia nada sin `--sync-modo tiempo_real`) y agrega `--anillo`:
  textura del pad REAL con el anillo de IDs 10–17 en sus posiciones medidas (`tools/generar_pad_anillo.py` →
  `models/.../pad_anillo.png`, solo offline; Gazebo sigue con `pad_anidado.png`) y el detector del dron
  (`real/detector_anillo.py` + `real/pad_layout_20261119.json`, copias de `dron_real_prueba/pi/real/`).
- `tools/campana_tiempo_real.py`: campaña A/B fase contra tiempo real, en paralelo, con tabla Markdown.

**Campaña** (`tools/campana_tiempo_real.py --nombre ab_anillo_n20 -n 20`, 23 nov): con anillo, todo lo medido en
el F450 (`--sensores-f450 --retraso-f450 --actitud-f450 --perturbacion-f450 --vibracion 0.6`, `--perdida-f450`,
`--fuente-z vz`) y la respuesta vertical ajustada a los vuelos del 23 nov (`--kv-z 2.0 --tau-z 0.17`: ~0.8 s; el
ajuste de los CSV reales dio retardo 0.14–0.36 s + τ 0.25–0.60 s). Condiciones: `lab` = seno 0.126 Hz ±6 cm;
`irreg` = `--perfil aleatorio` 0.08–0.35 Hz, 6 senos, ±10 cm, un mar distinto por corrida; `irreg_fuerte` =
0.10–0.30 Hz, ±12.5 cm. Éxito: aterrizó, e_xy real ≤ 10 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s.

| condición | modo | éxito | IC95 | t contacto med / p95 [s] | espera med [s] | \|v_rel\| media / p95 [m/s] | e_xy med / p95 [cm] | abortos | no aterrizó |
|---|---|---|---|---|---|---|---|---|---|
| lab | fase | 19/20 | 76–99 % | 34.3 / 69.1 | 5.2 | 0.40 / 0.43 | 4.4 / 7.7 | 57 | tiempo 1 |
| lab | tiempo_real | 18/20 | 70–97 % | 14.2 / 36.0 | 0.2 | 0.28 / 0.35 | 3.9 / 11.4 | 35 | – |
| irreg | fase | 15/20 | 53–89 % | 31.6 / 78.5 | 12.3 | 0.42 / 0.54 | 3.8 / 7.9 | 49 | tiempo 4 |
| irreg | tiempo_real | 19/20 | 76–99 % | 19.1 / 45.1 | 0.3 | 0.30 / 0.50 | 4.0 / 9.1 | 44 | – |
| irreg_fuerte | fase | 14/20 | 48–85 % | 24.8 / 62.3 | 11.1 | 0.41 / 0.52 | 5.6 / 9.6 | 55 | tiempo 5 |
| irreg_fuerte | tiempo_real | 20/20 | 84–100 % | 15.2 / 33.3 | 0.1 | 0.29 / 0.43 | 4.3 / 8.7 | 30 | – |

Lectura: con oleaje irregular el modo tiempo real aterriza más veces (39/40 contra 29/40; el modo fase agota los
90 s en 9 corridas), en la mitad del tiempo y sin esperas. Con la senoide del laboratorio empata (18 contra 19; sus
2 fallas son por e_xy de 11–12 cm, no por el contacto). El |v_rel| p95 en oleaje irregular (0.43–0.50 m/s) pasa
del objetivo de 0.4: en esas corridas la v_rel real fue ~0.15 m/s mayor que la prevista (el límite de
acercamiento del compromiso todavía permite 0.45 m/s). La senoide de 0.3 Hz ±12.5 cm no se incluyó: con la
respuesta vertical del F450 (~0.8 s) el dron no la sigue en ninguno de los dos modos (se queda alineando).
Tabla: `resultados_offline/tiempo_real_ab_anillo_n20.md`; logs: `logs_offline/tiempo_real/ab_anillo_n20/`.

## 17. Campaña B5: la simulación vuelve al código que voló y a lo medido en vuelo (25 nov 2026)

Rama `campana-b5` desde `github/main` (9e3913e), que tiene el código que voló el 24 nov. Detalle:
`COMPARACION_REAL_SIM.md` (vuelo frente a simulación) y `resultados_offline/recalibracion_b5.md` (valores
anteriores y nuevos, calibración y reproducción).

**Lo que cambia en la simulación** (nada de `aterrizaje_pd_ff.py` ni de `aterrizaje_tiempo_real.py`, que siguen
iguales a los de la Pi):
- `scripts/aterrizaje_sim_f450.py`: lanzador de Gazebo equivalente a `real/aterrizaje_f450.py`, con la capa de
  tiempo real (con `--tiempo-real`), el detector con anillo (`real/detector_anillo.py` y el layout medido) y el
  centro del ID 2 del layout. Opciones propias: `--sin-anillo`, `--realismo b5|b4` y `--semilla N` (corridas pareadas).
- `scripts/realismo_b5.py` (solo simulación): retención de telemetría medida en vuelo (0.10/s), perturbación
  aleatoria de 0.12 m/s² con 0.2 s de correlación (sesgo 0.064 sin cambio), retardo vertical extra de 0.08 s y escala
  por marcador (ID 2 −4.2 %, anillo −2.6 %; **estimado** de los saltos de h_cam en vuelo).
- Gazebo: pad con anillo (`pad_anillo.png`, 0.32 m). `oscilar_plataforma.py --perfil azar`: un ciclo por
  frecuencia al azar entre `--freq` y `--freq2`, como el Arduino de los vuelos 120–147; en B5 se usan
  0.2–0.5 Hz y 15 cm de carrera (`--amp 0.075`).
- `tools/campana_gazebo.py`: `--lanzador sim_f450` (por defecto) o `pd_ff` (B4), `--realismo`, `--semilla-base`
  (el intento k usa base + k), `--perfil`, `--freq2` y `--semilla-plat`; usa los modelos de este árbol, no los
  de `~/dron_f450_sim`.
- Prueba offline: `--realismo b5` (lo mismo, más la respuesta vertical: kv_z 4.0, tau_z 0.08, retardo extra
  0.10 s). `tools/campana_tiempo_real.py --mundo b5` con las condiciones `azar15`, `azar15_zz` y `seno0x_zz`.
- Herramientas: `tools/analizar_vuelos_reales.py` (plataforma medida, contacto con la vz del pad, respuesta
  vertical, saltos de marcador; sirve igual para vuelos y Gazebo). `comparar_vuelo_sim.py` ya no da una fracción
  de detecciones falsa con el anillo.

**Medición pendiente en el F450 real:** velocidad y trayectoria del carro del zigzag (por ejemplo, con video
cenital), escala absoluta de cada marcador (pose con el dron a altura conocida), escalones de actitud en hover y
la masa.

**Campaña B5 (25 nov, 110 intentos; `resultados_offline/campana_B5_resumen.md`, paquete `dron_paper_B5/`):**
principal 52/60 (76–93 %; B4: 28/60), "como en vuelo" 17/20, original 0.126 Hz 7/10, brazo m1 19/20 (no se
adopta). No hubo relevos ni tiempos agotados; las 14 fallas son toques a 10–14 cm (deriva lateral en el
compromiso). Ninguna mejora de la Fase 3 se adoptó para el dron real (`resultados_offline/fase3_mejoras_b5.md`).

**Campaña B5v2 (25 nov; `resultados_offline/campana_B5v2_resumen.md`, paquete `dron_paper_B5v2/`):** el brazo m1
(`--rt-t-prev 0.5`) en todas las condiciones de B5, pareado por semilla: 81 frente a 76 de 90 (p = 0.36), y
empate en la principal (52 frente a 52). A 0.3 Hz toca más rápido. No se adopta.

## 18. Campaña B6: ¿la ventana de contacto reduce |v_rel| al tocar? (1 dic 2026)

Evidencia de respaldo para el paper (la contribución, la ventana de contacto, ya se demostró en vuelo). Rama
`campana-b6`. Protocolo fijado antes de correr: `resultados_offline/campana_B6_protocolo.md`.

**Cambios (sin cambiar el comportamiento por defecto):**
- `scripts/aterrizaje_sim_f450.py --retardo-vz-extra S` (default 0): retardo del empuje en `enviar_actitud`
  además de los 0.08 s de `--realismo b5` (`realismo_b5.instalar(..., retardo_extra=S)`). Calibración
  (`resultados_offline/campana_B6_calibracion.md`, `tools/calibrar_b6.sh`, `tools/calibrar_vertical_b6.py`): con S = 0
  Gazebo ya da T 0.30 s y τ 0.31 s (vuelo: 0.30 y 0.33), así que **S = 0**. K: Gazebo 1.09, vuelo 1.25; un retardo
  no lo corrige y la escala del empuje es de la sección 1.
- `scripts/aterrizaje_tiempo_real.py`: el CSV por ciclo agrega el estado crudo del Kalman Z del pad (`rt_kf_z`,
  `rt_kf_v`, `rt_kf_a`). La verdad del pad ya estaba (`gt_plat_U`, `gt_plat_vU`).
- `tools/campana_gazebo.py --semilla N`: semilla de realismo fija por intento (para repetir uno con la misma); con
  `--sin-lanzar` ya no espera 60 s el aviso del EKF.
- `tools/campana_b6.sh` (brazos A/B/C intercalados por semilla, sesión de tmux `b6sim`) y `tools/paquete_b6.py`
  (tabla por brazo, Wilcoxon y McNemar pareados, figuras).
- Plataforma "como en vuelo" de B6: `--perfil azar --freq 0.2 --freq2 0.5 --amp 0.05` = **10 cm** de carrera
  (`--amp` es la semiamplitud; B5 usaba 15 cm). La verdad de Gazebo da 10.0 cm de pico a pico.

**Resultado (60 intentos, sin repeticiones; `resultados_offline/campana_B6_resumen.md`):** A (ventana completa)
19/20, |v_rel| mediana 0.25 m/s (3/20 > 0.35); B (sin modelo del retardo) 16/20, 0.30 m/s (9/20); C (sin compuerta
de velocidad) 17/20, 0.33 m/s (6/20). A frente a C: Hodges–Lehmann −0.066 m/s (IC −0.092 a −0.022), Wilcoxon
p = 0.007 (Holm 0.029). A frente a B: p = 0.17, no significativo. Éxito: sin diferencia significativa (McNemar
p ≥ 0.25). Predicción en A: sesgo +0.011 m/s, RMS 0.078 m/s. Las dos fallas por |v_rel| > 0.6 son transitorios del
contacto de Gazebo; las otras seis son deriva lateral, como en B5.
