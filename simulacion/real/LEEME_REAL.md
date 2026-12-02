# Transición simulación → dron real

Esta carpeta lleva el aterrizaje de la simulación (`scripts/aterrizaje_pd_ff.py`) al F450 con la Raspberry Pi 5 y el Pixhawk 1 (ArduCopter 4.7.1). El estimador, la ley PD + feedforward, las fases, la sincronía del contacto y el límite de acercamiento son **el mismo código** que se probó en Gazebo. Cambian las "orillas": la cámara, la calibración, el enlace y el modo de vuelo.

| Archivo | Para qué |
|---|---|
| `aterrizaje_real.py` | Aterrizaje en el dron. Sin `--volar` solo observa. |
| `prueba_camara.py` | Prueba en banco: cámara, detección, latencia, orientación y enlace con el Pixhawk. |
| `entradas_pi.py` | Cámara OV9281 con picamera2 (el cuadro más reciente, con el timestamp del sensor) y lectura de la calibración. |
| `config_dron.json` | Calibración, geometría de la cámara y del dron, pad, enlace MAVLink. Llenado con los datos de Carlos (3 nov); lo marcado VERIFICAR se comprueba en el banco. |
| `calib.npz`, `calib.json` | Calibración de la OV9281 del 3 nov (1280×800, 40 imágenes, RMS 0.121 px). |

> Nada de esta carpeta se ha corrido en el hardware: se probó con la prueba offline (cámara sintética y un modelo de vehículo que responde a comandos de ángulo). El orden de la sección 4 está pensado para encontrar los problemas en el banco y no en el aire.

## 0. Instalación en la Raspberry Pi

Copiar la carpeta `simulacion/` del repositorio `dron_f450` completa a la Pi como `~/dron_f450_sim` (es el nombre que usan los comandos de la Pi en este documento). **No correr `install.sh`**: es para la VM con Gazebo. En la Pi solo hace falta lo que el control de Carlos ya usa: Python 3 con NumPy, OpenCV con el módulo `aruco`, `pymavlink` y `picamera2`. El script de control importa Gazebo solo en la simulación, así que corre en la Pi sin él. Comprobación rápida:

```bash
cd ~/dron_f450_sim
python3 -c "import numpy, cv2, pymavlink, picamera2; cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50); print('OK')"
python3 real/aterrizaje_real.py --help
```

Los logs del dron van a `logs_real/` (mismo formato que los de Gazebo: `graficar_log.py` y `comparar_resumen.py` funcionan igual; las columnas `gt_*` quedan vacías).

## 1. Cómo encaja con el control de Carlos

Carlos ya resolvió la parte que la simulación no tenía: volar **sin fuente de posición**. Este código adopta su arquitectura y le agrega lo que se desarrolló en la simulación.

| | Control de Carlos (presentación de avance) | `aterrizaje_real.py` |
|---|---|---|
| Modo | GUIDED_NOGPS con `SET_ATTITUDE_TARGET` | Igual (`--salida actitud`) |
| Lazo horizontal | PD + FF en el marco nivelado, compensación de inclinación con la actitud del Pixhawk | Igual, con la actitud **del instante de la foto** y un filtro de Kalman de la posición relativa del pad |
| Vertical | Empuje = tasa de ascenso (0.5 mantiene altura) | Igual; la tasa sale del lazo vertical respecto a la plataforma (filtro armónico) |
| Feedforward | Existe, sin la aceleración real de la plataforma | Filtro armónico (frecuencia conocida, `--freq`). En Z se usa la predicción de la plataforma 0.25 s adelante, porque el mensaje no admite aceleración |
| Descenso | Solo con error horizontal < 10 cm | Fases alinear (0.80 m) → descenso → espera de sincronía a 0.20 m → compromiso → contacto, con abortos |
| Pad perdido | 0.3 s: nivelado, altura constante, reinicio | Igual (`--t-nivelar 0.3`); en el descenso además aborta a 0.5 s |
| Seguridad | No arma ni cambia de modo; prueba / banco / vuelo | No arma ni cambia de modo; observar por defecto, `--volar`; al contacto **no desarma** (el piloto desarma) |
| Ganancias X-Y | Kp 1.2, Kd 0.8, ±8° (11 nov, `hover_1m.py`: Kp 2.0, Kd 1.5, ±7°) | **Kp 1.0, Kd 1.8, Ki 0.3** (ωn 1.0, ζ 0.9, con integral), ±8°. Desde el 13 nov; antes Kp 0.64 / Kd 1.6. Ver 2.6 |
| Pad | ID 1 de 18 cm + ID 2 de 5 cm | Configurable. **Se recomienda el anidado**, ver 1.2 |

Lo que conviene seguir usando de Carlos: su calibración (ya copiada aquí), el servicio de MAVProxy, su modo banco para revisar motores sin hélices y el regulador de 5 V. Solo un script debe mandar comandos a la vez.

**Si `precland.py --bench` se interrumpe** antes de restaurar los parámetros, `GUID_OPTIONS` queda en 8 y el `thrust` pasa a ser empuje directo: 0.5 sería 50 % de acelerador, no "mantener altura". `aterrizaje_real.py` lo revisa y no arranca; `precland.py --fly` no lo revisa. Después de cada prueba de banco, confirmar `GUID_OPTIONS = 0`.

### 1.1 Ganancias horizontales: margen de fase

El PD horizontal manda ángulos y el Pixhawk tarda en alcanzarlos. Con ~0.1 s de retardo de visión y enlace, el margen de fase del lazo según la rapidez de la respuesta de actitud es:

| Ganancias | Actitud 0.15 s | 0.25 s | 0.4 s | 0.5 s |
|---|---|---|---|---|
| Kp 1.2, Kd 0.8 (Carlos) | 22° | 15° | 6° | 1° |
| Kp 4.0, Kd 3.6 (simulación, salida de velocidad) | 26° | 15° | 5° | 1° |
| **Kp 0.64, Kd 1.6 (defecto aquí)** | **53°** | **45°** | **36°** | **31°** |

**Medido en vuelo (12 nov, entrega 3, sección 2.5):** del comando del script a la actitud medida hay 0.10–0.18 s de retardo y una constante de tiempo de 0.15–0.27 s; con la visión (~30 ms), T ≈ 0.17 s y τ ≈ 0.20 s. Con esa planta:

| Ganancias | Margen de fase | ζ mínimo de los polos | Prueba offline (F450, 0.2 y 0.3 Hz) |
|---|---|---|---|
| **Kp 0.64, Kd 1.6 (defecto)** | **43°** | **0.60** | 16/16 aterrizajes |
| Kp 2.0, Kd 1.5, ±7° (`hover_1m.py`, 11 nov) | 16° | 0.19 | 2/8; en 6 oscila en X-Y a ~0.4 Hz (±15–50 cm) sin poder alinear en 90 s |
| Kp 0.56, Kd 1.2 (ωn 0.75, ζ 0.8) | 43° | 0.70 | 7/8 (1 pad perdido); sin mejora clara sobre el defecto |

**Corrección del 13 nov (sección 2.6):** el dron real voló 72 s y aterrizó con Kp 2.0 / Kd 1.5 sobre el pad quieto. El lazo sí resultó poco amortiguado, como indicaba el margen, pero la prueba offline exageró la amplitud: en vuelo el error fue de 6.6 cm de mediana, no de ±15–50 cm. Además, las ganancias de esta tabla (Kp 0.64 / Kd 1.6) son demasiado blandas para la perturbación medida. El defecto pasó a Kp 1.0 / Kd 1.8 con integral.

La tabla siguiente es la estimación anterior (3 nov), cuando no había datos de vuelo.

En el log 168 de Carlos, el objetivo de ángulo que genera ArduCopter llega al 93 % de un escalón de 5° a los ~0.4 s (moldeado con `ATC_INPUT_TC` = 0.1 s). A eso se suma la respuesta del dron, que en banco no se puede medir porque está apoyado. Una respuesta total de 0.4–0.5 s es plausible. Con poco margen el dron oscila: en la prueba offline, con 0.4 s y ganancias más altas, el error horizontal llegó a ±60 cm y el dron se alejó 5 m. Con el defecto actual aterrizó 14 de 14 veces, de 0.15 a 0.5 s de respuesta, con 2–6 cm de error horizontal al tocar. Cuando se mida la respuesta real (paso 4), se pueden subir las ganancias (`--wn-xy`, `--zeta-xy`).

### 1.2 El pad anidado y lo que ve la cámara cerca del contacto

Con la calibración del 3 nov (fx 1125.7 a 1280×800: campo de 59° a lo ancho y 39° a lo alto; lo alto de la imagen va hacia la nariz) y el lente a 5 cm del pad al tocar (10 cm bajo el Pixhawk, Pixhawk a 15 cm del piso), con el dron centrado sobre el punto de aterrizaje:

| Marcador | Tamaño en la imagen | Se sale de la imagen con el lente a menos de |
|---|---|---|
| ID 1 de 18 cm | 238 px a 0.85 m (altura de alineación) | 25 cm, es decir, las patas a 20 cm: justo en `h_commit` |
| ID 2 de 2 cm, en la celda (2, 2) del ID 1 | 26 px a 0.85 m, 90 px a 25 cm | 7 cm (patas a 2 cm), centrado; con 2 cm de error hacia la nariz, 13 cm |

El ID 2 no está en el centro del ID 1, sino 1.5 cm hacia un lado y 1.5 cm hacia otro, y la imagen es más estrecha a lo largo del dron. Por eso el ID 2 se pierde en los últimos 2–8 cm. En el compromiso (0.35 m/s) eso son 0.1–0.2 s sin visión, que el filtro cubre con la predicción, y la fase de compromiso no aborta por pad perdido. Gazebo ahora reproduce esta geometría (README, sección 11); antes, con la cámara a 13.5 cm del pad al tocar, era más optimista.

Hay que comprobar en el banco que el ID 2 se detecta de 7 a 30 cm: el foco quedó fijo a la distancia de vuelo y de cerca la imagen puede salir borrosa. Si a 0.85 m el ID 2 no se detecta, no pasa nada: se usa el ID 1.

**El ID 2 anidado impide que OpenCV lea el ID 1 cuando la cámara resuelve el ID 2.** Con 1280×800 eso pasa por debajo de ~1.6 m; en Gazebo (3 nov) el control se quedó con el ID 2 de 12–15 px y 10–20 cm de error de profundidad, y falló a 0.2 y 0.3 Hz. Desde el 3 nov, si el ID 1 no aparece, `vision_pad.py` lo busca otra vez en la imagen reducida a 1/2, 1/4 y 1/8 (ahí el ID 2 es una mancha) y refina sus esquinas en la imagen completa. En la prueba sintética, el ID 1 se lee en el 100 % de las imágenes con el lente de 0.6 a 2 m y en el 60–90 % a 0.4–0.5 m; más abajo se usa el ID 2, con 56 px o más. Cuesta 2–3 ms más por cuadro en una PC; en la Pi hay que medirlo con `prueba_camara.py`. Por eso `config_dron.json` usa ahora `"preferir": "grande"`, y se descartan los marcadores de menos de 20 px.

`precland.py` usa el marcador más chico y apunta a su centro. Con el pad anidado tiene dos problemas: desde ~1.6 m solo verá el ID 2, pequeño, y apunta ~2 cm fuera del centro del ID 1. Este script corrige los dos (búsqueda reducida y `centro_chico_m: null`).

### 1.3 Si la Flight Cage tiene motion capture

Si se puede mandar la posición del motion capture al Pixhawk (como posición externa del EKF), el dron sabría su posición. Entonces se podría usar la arquitectura validada en Gazebo: GUIDED con `--salida velacc`, más precisa porque manda el feedforward de aceleración. Para la primera etapa se recomienda la de Carlos, que no depende de eso. El motion capture sirve de todos modos como verdad de terreno para las métricas del paper.

## 2. Antes de volar

### 2.1 Altura del dron sin GPS: integral de la vz, no el barómetro

Sin GPS no llega LOCAL_POSITION_NED. Lo único que hay es GLOBAL_POSITION_INT, y su `relative_alt` sale del barómetro. Con el dron quieto en la mesa, Carlos midió (60 s):

| Dato | Ruido (sd) | Pico a pico |
|---|---|---|
| `relative_alt` | 12 cm | 65 cm |
| `vz` del EKF | 1.2 cm/s | 6 cm/s |

El control vertical es relativo al pad: la altura de la plataforma se estima como altura del dron menos la distancia que mide la cámara. Una deriva lenta de la altura del dron se cancela, porque entra igual en las dos. El ruido rápido, en cambio, entra directo al lazo. Por eso `config_dron.json` usa `"fuente_z": "vz"`: la altura del dron es la integral de la `vz` del EKF, que es suave. Su deriva (unos cm en 20 s) la absorbe el estimador de la plataforma, como cualquier deriva lenta.

En la prueba offline con la telemetría medida del F450 (5 corridas por condición, 0.1/0.2/0.3 Hz; `resultados_offline/sensores_f450.txt`):

| Altura del dron | Error de altura (RMS, mediana) | Contacto con la plataforma subiendo (la fase buscada) |
|---|---|---|
| Ideal (SITL con GPS) | 5.2 cm | 15/15 |
| `relative_alt` (barómetro), 50 Hz | 9.1 cm | **8/15** |
| `relative_alt`, 4 Hz | 10.8 cm | 9/15 |
| **Integral de `vz`, 50 Hz** | **5.2 cm** | **15/15** |
| Integral de `vz`, 4 Hz | 5.4 cm | 13/15 |

Con el barómetro, el ruido engaña a la sincronía: la mitad de los contactos caen con la plataforma bajando. Con la integral de la `vz` el resultado es igual al del sensor ideal. **Confirmado en Gazebo** (4 nov, salida actitud con `--ruido-f450`, 9 corridas por fuente): con el barómetro, error de altura 9.4 cm, 6 abortos y el peor contacto a 0.55 m/s; con la integral de `vz`, 4.2 cm, sin abortos y el peor a 0.48 m/s (README, 11.5). El modelo de barómetro del arnés es una aproximación (deriva con constante de tiempo de 3 s); el paso 2 de la sección 4 mide la deriva real de las dos fuentes en el dron.

### 2.2 Tasa de la telemetría

MAVProxy publica a 4 Hz (`MAV1_*` = 4). A 4 Hz la telemetría llega con hasta 0.25 s de edad, cerca del límite de aborto (`--t-tel-max 0.3`). El script pide 50 Hz con `SET_MESSAGE_INTERVAL` y **lo repite cada 2 s**. Un `REQUEST_DATA_STREAM` de MAVProxy o de Mission Planner puede volver a poner los mensajes a la tasa del stream, así que pedirlo una sola vez no es suficiente. Al arrancar, el script mide la tasa real y **no vuela si es menor que 20 Hz** (`"tasa_min_hz"`). `prueba_camara.py --mav` muestra la tasa.

### 2.3 Lista

- [x] Calibración (`calib.npz`), `t_cam_m` [0, 0, 0.10], `alt_patas_m` 0.15, pad anidado (lado chico 0.02, `centro_chico_m` null), `fuente_z` vz.
- [x] **Orientación de la cámara:** arriba de la imagen = **cola** (`"arriba_imagen": "atras"`, `cam_yaw 180` en `hover_1m.py`). Medido en vuelo el 11 nov (sección 2.5). Si se desmonta la cámara, repetir la prueba de mover el pad 25 cm con `prueba_camara.py`; la revisión visual con la flecha del video falló una vez.
- [ ] **Pad impreso:** medir con regla el lado del cuadro negro del ID 1 (18 cm) y del ID 2 (2 cm), y confirmar que salió del PDF del paquete (el ID 2 en la celda (2, 2), con la misma orientación).
- [x] **Puertos de MAVProxy en la Pi** (Carlos, 11 nov): 14551 scripts de control (este script y `hover_1m.py`, **nunca los dos a la vez**), 14552 lecturas (`prueba_camara.py --mav`, `medir_altura.py`), 14553 `grabador_vuelo`, 14550 estaciones de tierra.
- [ ] **Modos del radio:** FLTMODE1 a 6 están en STABILIZE, así que el radio no puede pasar a GUIDED_NOGPS. Ni `precland.py --fly` ni `aterrizaje_real.py --volar` pueden funcionar así. Propuesta (cambio de parámetros, decisión del equipo): una posición del switch en GUIDED_NOGPS (modo 20), otra en ALT_HOLD (2) y otra en STABILIZE (0). Así se sale de GUIDED_NOGPS a un modo en que el piloto controla.
- [ ] **Exposición:** el config fija 4 ms con ganancia 2. Con exposición automática y poca luz, la cámara eligió 15 ms; a 30°/s de giro eso son ~9 px de barrido. Revisar las imágenes en la Flight Cage (`prueba_camara.py --guardar 5`) y ajustar la ganancia.
- [ ] **Alimentación de la Pi:** registró bajo voltaje desde el arranque (`get_throttled = 0x50000`: hubo bajo voltaje y hubo reducción de frecuencia). Con la CPU frenada, la detección se alarga. Revisar con `vcgencmd get_throttled` después de cada prueba; debe dar `0x0`.
- [ ] **Pixhawk:** `GUID_OPTIONS = 0` (el script lo verifica). `FS_GCS_ENABLE = 0` y `BATT_MONITOR = 0`: no hay failsafe de enlace ni de batería. Con la LiPo 3S de 2200 mAh, llevar el tiempo de vuelo a mano. Si el script muere, ArduCopter nivela y mantiene altura a los `GUID_TIMEOUT` = 3 s, pero sin GPS el dron deriva: el piloto debe tomar el control.
- [ ] **Escala del `thrust`:** verificada en el código de ArduCopter (`handle_message_set_attitude_target`): con `GUID_OPTIONS = 0`, `(thrust − 0.5)·2·WP_SPD_UP` al subir y `(0.5 − thrust)·2·WP_SPD_DN` al bajar. Con el F450: 2.5 m/s y 1.5 m/s. No es `PILOT_SPD` como dice `fc.py`. El script lee `WP_SPD_UP/DN` del Pixhawk. (Pendiente 7 de Carlos.)

### 2.4 Avance del 9 nov (reporte de Carlos, `CAMBIOS_F450_20261109.md`) y lo que cambió aquí

**Hardware y parámetros que cambiaron (no los toca este paquete):**
- **Enlace:** Pi ↔ Pixhawk por UART (TELEM2 → GPIO14/15, 921 600 baud, sin cable de 5 V). Sigue pasando por MAVProxy.
- **Alimentación:** Pixhawk por módulo de potencia; Pi por buck desde la LiPo (`get_throttled = 0x0`: resuelto el bajo voltaje).
- **Marco:** `FRAME_TYPE 18` (BetaFlight X Reversed), con los motores remapeados. La nariz es la flecha del Pixhawk (brazos rojos).
- **Batería y radio:** `BATT_MONITOR 4`, `RC6_OPTION 153` (armar/desarmar con la perilla VrB), level hecho.

**Cambios en este paquete por ese reporte:**
- **Orientación de la cámara:** `config_dron.json` usa `"arriba_imagen": "atras"`, como comprobó Carlos con video. Falta repetir B2 con el montaje definitivo.
- **Retraso de la telemetría:** por UART, MAVProxy entrega en ráfagas (mediana 2–5 ms, p95 160–180 ms, máximo ~300 ms, huecos de 150–280 ms). Con eso:
  - el límite de edad de la telemetría (`--t-tel-max`) abortaba descensos con 0.3 s; ahora es **0.5 s**;
  - cada detección actualiza X-Y de inmediato (no usa la posición del dron, solo su actitud) y la parte vertical **espera la telemetría de su instante** (hasta `--espera-tel` 0.4 s). Antes se usaba la última muestra disponible: con el dron bajando a 0.5 m/s y 0.2 s de retraso, eso son 10 cm de error en la altura de la plataforma.
- **Resultados offline con ese retraso** (`resultados_offline/retraso_mavproxy_f450.txt`, 5 corridas × 0.2/0.3 Hz): aterrizaron 10/10 en cada condición. Las diferencias de error de altura entre "sin retraso", "con retraso" y "con retraso + espera" quedaron dentro de la variación entre corridas. El efecto claro era el aborto por telemetría vieja, ya corregido. Falta verlo en Gazebo con `--retraso-f450` (README, 11.6).
- **El ruido de altura medido por UART** (barómetro sd 9.8 cm, 65 cm p-p; integral de `vz` 2.6 cm, 7.7 cm) coincide con el modelo `--ruido-f450` de la simulación (11.3 / 57 y 2.5 / 8.4 cm).

**Recomendado:** cambiar MAVProxy por mavlink-router, que reenvía sin ráfagas y gasta menos CPU (MAVProxy usa 27 %).

**Antes de cualquier vuelo con hélices (seguridad):**
1. **Hélices de los brazos blancos:** se aflojaron solas en 4 s a giro mínimo. No volar hasta resolverlo. Con `FRAME_TYPE 18` todos los motores giran al revés que en un X normal. Para cada motor hay que revisar dos cosas:
   - **la rosca:** la tuerca debe apretar girando *contra* el giro del motor (motor horario ↔ rosca izquierda);
   - **la hélice:** el borde de ataque, el más alto, debe ir hacia adelante en el sentido de giro.
   La prueba del 9 nov (nariz que cae al acelerar) se hizo con esas hélices flojas: no sirve para juzgar el control.
2. **Motores 1 y 3 se movían desarmados:** calibrar los ESC antes de volar.
3. **Failsafes:** `FS_THR_ENABLE` (hoy 0); `BATT_LOW_VOLT` a ~10.5 V para 3S (hoy 8.9 V); `BATT_FS_LOW_ACT` a 1 = Land (hoy 2 = RTL, que no funciona sin GPS).
4. **Armar con una perilla (`RC6_OPTION 153`):** un desarme por ese canal apaga los motores aunque el dron esté en el aire. Una perilla analógica se puede mover sin querer. Conviene un switch de dos posiciones con protección, o al menos confirmar en tierra el punto exacto de armado/desarmado.
5. **Radio:** calibrar sticks y quitar trims, para que `RC3_MIN` y `RC4_TRIM` dejen de moverse.

### 2.5 Entrega 3 de Carlos (vuelos del 10–11 nov) y lo que cambió aquí

Analizado con `tools/analizar_vuelo_f450.py` (sesiones 040–045 del grabador y los `hover_*.csv`); salida completa en `resultados_offline/analisis_vuelos_f450_12nov.txt`.

**Lo que confirman los datos:**
- **Cámara: arriba de la imagen = cola.** Con la orientación correcta, el error ya compensado no debe cambiar cuando el dron se inclina. En 4 vuelos la pendiente (m/rad) fue 0.06–0.66 con 180° contra 1.7–3.3 con 0°, el valor que se usó al volar. Con 0°, el lazo empujaba el dron lejos del pad (error de 0.3 a 0.7 m). Coincide con el análisis de Carlos. `config_dron.json` ya tenía `"atras"`, que equivale a 180°.
- **Respuesta de actitud:**
  - objetivo → actitud (6 min en el aire, coherencia ≥ 0.88): retraso equivalente de 40–45 ms a 1.2 Hz y ~80 ms a 3 Hz, con sobrepico (|H| 1.3 a 1.2–2 Hz);
  - comando del script → actitud (3 tramos en GUIDED_NOGPS, 15 s): retardo 0.10–0.18 s, constante de tiempo 0.15–0.27 s. Incluye el moldeado `ATC_INPUT_TC` y el enlace.
  Sección 1.1: con las ganancias por defecto el margen es 43°; con Kp 2.0 / Kd 1.5, 16°.
- **Detección del pad:** con el pad dentro de la imagen se detecta el **95 %** de los cuadros (huecos de 1–2 cuadros); con giros de más de 40°/s, 70 %. La cifra de 40–55 % del reporte cuenta también los tramos con el pad fuera de la imagen (por la orientación equivocada y por el campo corto hacia adelante y atrás: ±0.35 m a 1 m). No hay video para clasificar los huecos de más de 0.25 s.
- **Vertical en GUIDED_NOGPS:** la excitación fue muy pequeña (±0.05–0.09 m/s); el ajuste (retardo 0.2 s, τ 0.25 s) es de **baja confianza**. No cambia el modelo vertical de la simulación.
- **Batería:** en la sesión 045 bajó a 8.8 V en el aire (1 % del tiempo), por debajo de los 9 V de aborto de `hover_1m.py` y de `BATT_LOW_VOLT` 8.9. Carlos ya sospecha que está gastada.

**El fallo por vibración (sesión 040, Pixhawk montado rígido):**
- Desde el despegue, la `vz` del EKF marcó −2 a −12 m/s mientras el barómetro subía; vibración Z 29 m/s² de mediana y +445 de clipping.
- En GUIDED_NOGPS el dron subió de 1.1 a 2.4 m en 1.4 s aunque el script pedía bajar. El lazo vertical del Pixhawk y la integral de la `vz` de este script usan la misma `vz`, así que ninguno lo puede corregir.
- **ALT_HOLD tampoco sirve de salida** en ese caso (usa la misma altura); la salida es STABILIZE.
- Sobre espuma (042–045), la diferencia entre la subida del EKF y la del barómetro no pasó de 1.5 m/s.

**Cambios en el paquete:**
- **Monitor de altura** (`MonitorAltura` en `aterrizaje_pd_ff.py`, activo por defecto). El script pide SCALED_PRESSURE, VIBRATION y EKF_STATUS_REPORT y revisa:

  | Prueba | Falla si | Espuma (042–045) | Rígido (040) |
  |---|---|---|---|
  | Subida del EKF − subida del barómetro (1 s) | > 2 m/s durante 0.5 s | máx 1.4 m/s | mediana 3.5, hasta 11 |
  | Clipping del acelerómetro | ≥ 20 en 5 s | máx 9 | hasta 131 |
  | `pos_vert_variance` del EKF | > 0.5 | ≤ 0.07 | hasta 5 |
  | Velocidad aparente de la plataforma (altura del dron − distancia de la cámara) | > 1 m/s durante 0.3 s | — | — |
  | Vibración Z media en 1 s | > 30: no toma el control; en vuelo solo avisa | máx 29 | hasta 36 |

  - Antes de tomar el control lo revisa 1 s; si falla, no manda nada y pide STABILIZE.
  - En vuelo, si falla (fuera del compromiso), deja el dron nivelado, termina con `altura_inconsistente` y pide STABILIZE.
  - **Mientras espera** a que el piloto pase a GUIDED_NOGPS (dron armado, en STABILIZE o ALT_HOLD), ya revisa y avisa cada 2 s: "NO pasar a GUIDED_NOGPS ni a ALT_HOLD; aterrizar en STABILIZE". Ese es el aviso útil: al entrar a GUIDED_NOGPS o ALT_HOLD, el que sube el dron es el propio Pixhawk.
  - Repitiendo las sesiones reales: en 042, 043 y 045 no hubo ninguna alarma. En 040, en cada vuelo de más de 3 s la alarma llegó entre 0 y 1.7 s después del despegue. En el vuelo del incidente llegó a 1.2 s, más o menos cuando el piloto pasó a GUIDED_NOGPS.
  - Offline, con la `vz` del EKF llevada a +4 m/s en vuelo (`--falla-vz`), lo detectó ~1 s después del inicio de la falla, con la prueba de la cámara. No impide la subida: avisa para que el piloto actúe. Lo que la evita es el montaje sobre espuma.
  - En 43 corridas offline sin falla, no hubo falsas alarmas.
  - `--sin-monitor` no se permite con `--volar`. Umbrales: `--mon-dif`, `--mon-clip`, `--mon-var`, `--mon-vib`, `--mon-vplat`.
- **`config_dron.json`:** URL `udpin:127.0.0.1:14551`, nota de orientación con la medición, `MOT_THST_HOVER` 0.569 y PWM de hover informativos.
- **Simulación** (no aplica al dron; `aterrizaje_real.py` lo rechaza):
  - `--perdida-det` / `--perdida-f450`: descarta detecciones en ráfagas (F450: 5 %, 2.2 cuadros);
  - en la prueba offline, `--actitud-f450` (retardo 0.13 s, τ 0.20 s) y `--falla-vz`.
  - Resultados: `resultados_offline/actitud_f450_12nov.txt` (README 11.7).

**Pendiente antes de que este script vuele:**
1. **Probar en seco que `cam_yaw 180` es correcto** (pad 25 cm hacia los brazos rojos → "adelante" crece): con `prueba_camara.py` y con `hover_1m.py`.
2. **Vuelo de identificación:** ALT_HOLD, toques bruscos de roll y pitch, 1–2 min, con el grabador encendido. Con `tools/analizar_vuelo_f450.py` sale la respuesta de actitud con buena coherencia.
3. **`t_cam_m`, `alt_patas_m` y la masa** (cinta y báscula).
4. **Batería:** cambiarla o revisarla antes de volar con este script. Revisar también `BATT_LOW_VOLT` (8.9 V) y `BATT_FS_LOW_ACT` (sigue en 2 = RTL, que no funciona sin GPS).
5. **Failsafe del radio:** `FS_THR_ENABLE 3` ya está. Falta comprobar que el receptor deja de mandar (o baja el canal 3) al apagar el radio.
6. **Salida del piloto:** si el script avisa "ALTURA DEL EKF NO CREIBLE", pasar a **STABILIZE**, no a ALT_HOLD. Hoy `hover_1m.py` aborta a ALT_HOLD: con el EKF mal, eso no frena la subida.

### 2.6 Entrega 4 de Carlos (vuelos del 12 nov: hover de 72 s y aterrizaje automático) y cambios del 13 nov

Vuelos con `hover_1m.py` y `aterrizar.py` de Carlos (Kp 2.0 / Kd 1.5 / ±7°, sin integral, pad quieto). Análisis: `resultados_offline/analisis_vuelos_f450_13nov.txt` y `resultados_offline/perturbacion_f450_13nov.txt`.

**Lo que midieron (y lo que cierra):**
- `cam_yaw 180` confirmado en vuelo. Detección del pad: 100 % en el hover y 97 % en el aterrizaje.
- Lente a **0.057 m** del pad con el dron apoyado → `alt_patas_m` 0.157 (con `t_cam_m[2]` 0.10, aún sin medir con cinta).
- Escala del empuje confirmada: pidiendo −0.15 m/s el dron bajó a −0.145 m/s (`WP_SPD_DN` 1.5).
- `MOT_THST_HOVER` 0.525; batería a 10.0–10.5 V bajo carga.
- Sesión 051 (151 s en el aire): el monitor de altura no dio ninguna alarma; vibración Z 15.6 m/s² de mediana, clipping 0.

**Lo que cambia nuestro modelo:**
1. **Kp 2.0 / Kd 1.5 funciona en el dron real** (pad quieto): error radial de 6.6 cm de mediana y aterrizaje con menos de 8 cm de error en la bajada. La entrada del aterrizaje (47 cm de error) muestra un vaivén de ~0.45 Hz poco amortiguado (5 → 5 → 3 cm), coherente con el margen de fase bajo. La predicción de que no aterrizaría (sección 2.5) fue demasiado pesimista.
2. **El dron real tiene sesgo y perturbación horizontales que la simulación no tenía:**
   - sesgo fijo de ~3 cm por eje con Kp 2.0, es decir, ~0.064 m/s² (0.4° de trim);
   - perturbación de ~0.10 m/s² (desviación estándar, ~1 s de correlación);
   - el dron se inclina ~1.2 veces lo que marca el objetivo del Pixhawk entre 0.25 y 0.8 Hz (medido también en ALT_HOLD y STABILIZE).
   Con eso, un modelo lineal del lazo de Carlos da 7.2 cm de mediana y 29 % del tiempo a menos de 5 cm (real: 6.6 cm y 33 %).
3. **Con nuestras ganancias anteriores (Kp 0.64 / Kd 1.6, sin integral) ese sesgo dejaría el dron a ~9 cm por eje** (15 cm de mediana radial). El script no habría alineado (pedía 5 cm) y habría abortado (12 cm).

**Cambios en `aterrizaje_pd_ff.py` (solo con `--salida actitud`):**

| Qué | Antes | Ahora | Por qué |
|---|---|---|---|
| Ganancias X-Y | ωn 0.8, ζ 1.0 (Kp 0.64, Kd 1.6) | **ωn 1.0, ζ 0.9 (Kp 1.0, Kd 1.8)** | más rigidez contra la perturbación; margen de fase ~32° (Carlos: 15°) |
| Integral X-Y | no había | **`--ki-xy` 0.3**, límite 0.3 m/s², solo con el pad a menos de 30 cm | quita el sesgo del trim |
| Filtro X-Y (`--q-xy`) | 0.02 | **0.5** | el movimiento relativo incluye la aceleración del dron; con 0.02 la velocidad estimada se atrasaba ~0.15 s |
| Descenso (`--k-radio` 0.25) | abortaba y subía con e_xy > 12 cm | **solo baja si e_xy < min(12 cm, max(4 cm, 0.25 × altura))**; si no, mantiene la altura | regla de `aterrizar.py`, probada en vuelo |
| Altura de espera (`--h-commit`) | 0.20 m | **0.40 m** | a 0.20 m el pad sale de la imagen con 9 cm de error |
| Compromiso | al llegar la fase de la plataforma | además exige estar centrado; si no, espera la siguiente ventana | |
| Alineación | 5 cm durante 0.8 s | **8 cm durante 0.5 s** | con ±7 cm de vaivén, 5 cm casi nunca se cumple |
| Pad perdido | nivelado a 0° | **nivelado con el trim aprendido por la integral** | a 0° exactos el sesgo aleja el dron 1 m en ~5 s |

**Prueba offline con la perturbación del F450** (`--perturbacion-f450`, plataforma a 0.2 y 0.3 Hz, 4 corridas por celda; `resultados_offline/perturbacion_f450_13nov.txt`): ver la tabla del archivo. Resumen:
- lógica anterior: no aterrizó ninguna vez (pad perdido);
- lógica nueva: aterriza en la mayoría, con |v_rel| ≤ 0.45 m/s, pero **el error al tocar es de 3–13 cm**; el criterio de 5 cm solo se cumple en parte de las corridas.

**Límites que hay que tener presentes:**
- El modelo offline sigue siendo más pesimista que el dron real: con las ganancias de Carlos, este script aterriza pocas veces en la simulación, y el dron real aterrizó con el script de Carlos. Los números offline son una cota conservadora, no una predicción.
- La lógica nueva (integral, descenso por radio, espera a 0.40 m) **no se ha probado en Gazebo ni en vuelo**. Antes de volarla: Gazebo (sección 3) y `--solo-observar` en el dron.
- Si el dron pierde el pad cerca de la plataforma, sin referencia de posición deriva ~0.3 m/s en pocos segundos. El piloto debe estar listo para tomar el control.
- Todo lo volado hasta ahora es con el pad quieto. Falta el vuelo con la plataforma oscilando.

**Pendientes de Carlos (entrega 4):** masa, `t_cam_m` y altura del Pixhawk con cinta, vuelo de identificación (ALT_HOLD con toques de 10–15°), prueba con la plataforma en movimiento, código del Arduino (Francisco), logs .bin, fotos, hélice o motor D. **La Pi se apagó otra vez ~3 s después de armar** en un intento: hay que resolver su alimentación antes de volar con cualquier script.

## 3. Ensayo en Gazebo (recomendado antes del dron)

El mismo modo corre en SITL. Así se prueba la cadena completa en GUIDED_NOGPS sin arriesgar el dron:

```bash
# terminal 3, SITL con la vertical del F450 (barometro con ruido y deriva, EKF sin vz de GPS):
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console -w \
    --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_realismo.parm
# en MAVProxy:  mode guided / arm throttle / takeoff 2 / position 1.5 0 0
/usr/bin/python3 ~/dron_f450/simulacion/scripts/aterrizaje_pd_ff.py --salida actitud --estimador armonico \
    --freq 0.3 --sync --fuente-z vz --tasa-min 20
# el script espera; en MAVProxy:  mode GUIDED_NOGPS   -> empieza a mandar
```

`--fuente-z vz` usa la integral de la velocidad vertical, como en el dron. Para ver el efecto del barómetro, repetir con `--fuente-z global`. Conviene probar también:
- **Cambiar de modo a mitad del descenso** (`mode guided`): el script debe terminar en el acto.
- **Ctrl+C:** el dron se nivela y mantiene altura.
- **Matar el script** (`kill -9`): ver qué hace ArduPilot al vencer `GUID_TIMEOUT`. Según el código de ArduCopter, se nivela y mantiene altura; hay que confirmarlo aquí antes de confiar en ello.
- **Tapar el pad** (o sacarlo de la imagen con `position`): nivelado a los 0.3 s.

La respuesta de actitud del Iris de SITL no es la del F450: este ensayo valida la lógica, no las ganancias.

## 4. Pruebas en el dron, en orden

1. **Banco, sin hélices, solo cámara:**
   ```bash
   python3 real/prueba_camara.py --segundos 30
   ```
   - Detección ≥ 25 Hz; anotar la latencia y el tiempo de detección.
   - Pad quieto debajo: la distancia "abajo" coincide con la cinta (con el ID 1 y con el ID 2).
   - Pad hacia la nariz: "adelante" crece; hacia la derecha: "derecha" crece. Si no, cambiar `arriba_imagen`.
2. **Banco, con el Pixhawk conectado** (14552 = puerto de lecturas de MAVProxy):
   ```bash
   python3 real/prueba_camara.py --mav udpin:127.0.0.1:14552 --segundos 30
   ```
   - Tasa de GLOBAL_POSITION_INT y ATTITUDE ≥ 20 Hz. Si sale ~4 Hz, el Pixhawk no está aceptando `SET_MESSAGE_INTERVAL` por esa ruta: avisar antes de seguir.
   - Deriva de `global` (barómetro) contra `vz` (integral) con el dron quieto: la de `vz` debe ser mucho menor.
   - `GUID_OPTIONS = 0`, `WP_SPD_UP/DN`, `FS_GCS_ENABLE`.
   - Inclinar el dron unos grados con el pad quieto: la posición "nivelado" casi no cambia.
3. **Banco, script completo observando:** `python3 real/aterrizaje_real.py --freq 0` y mover el pad a mano. El log en `logs_real/` debe seguir el movimiento (`graficar_log.py` lo grafica).
4. **Vuelo estacionario manual sobre el pad, script observando** (`--freq 0`, sin `--volar`). El piloto vuela en ALT_HOLD. Con esto se mide:
   - el ruido y la deriva de la altura del Pixhawk contra la altura de la cámara;
   - la respuesta de actitud (roll y pitch del log), para recalibrar la prueba offline y afinar las ganancias.
   **Mandarme estos logs antes del paso 5.**
5. **Primer aterrizaje, plataforma quieta:** `python3 real/aterrizaje_real.py --freq 0 --volar`
   1. El piloto despega y coloca el dron a ~0.8–1 m sobre el pad en ALT_HOLD.
   2. Pasa a GUIDED_NOGPS con el switch: el script alinea, desciende y toca.
   3. Al contacto, el dron queda nivelado y empujando hacia abajo: **el piloto desarma**.
   - Abortar en cualquier momento = cambiar de modo con el switch.
6. **Plataforma oscilando:** `--freq 0.1`, luego `0.2`, luego `0.3`, siempre con la frecuencia programada en el Arduino. Con `--etiqueta` para comparar después con `tools/comparar_resumen.py logs_real/resumen.csv`.

## 5. Riesgos conocidos

- **Respuesta de actitud lenta:** las ganancias por defecto la toleran (sección 1.1); subirlas solo después del paso 4.
- **Altura del Pixhawk:** el barómetro del F450 es demasiado ruidoso para el lazo vertical (sección 2.1); por eso se usa la integral de la `vz`. Si en vuelo la `vz` resulta ruidosa (vibración) o con sesgo grande, se verá en el paso 4.
- **Efecto suelo sobre el barómetro y la `vz`:** cerca de la plataforma, el aire de los rotores cambia la presión. Afecta poco a la integral de la `vz` en los ~2 s del final, pero conviene revisarlo en el log del paso 5.
- **ID 2 aparte:** los últimos 15–30 cm a ciegas (sección 1.2).
- **Plataforma moviéndose en X-Y:** el filtro horizontal supone velocidad relativa constante. Con las ganancias conservadoras, el seguimiento de un movimiento X-Y rápido será limitado. En simulación solo se probó el movimiento vertical.
- **Límite de acercamiento con un dron lento:** en la prueba offline con una respuesta vertical lenta (P 1.5, 0.25 s) a 0.5 Hz, el límite bajó el peor contacto de 0.67 a 0.36 m/s (3/3 dentro de criterio, contra 2/3 sin límite). Pero en 1 de 3 corridas, con o sin límite, la plataforma alcanzó al dron mientras esperaba a 20 cm: el límite corrige el comando, no la inercia. Si la respuesta vertical del F450 resulta lenta, subir `--h-commit` (p. ej. 0.30) y quedarse en frecuencias bajas.
- **Contacto:** el script no desarma. Si el piloto tarda, el dron sigue empujando hacia abajo sobre una plataforma que se mueve. Acordar quién desarma y en qué momento.

## 6. Qué cambió en `aterrizaje_pd_ff.py` para esto

- `--salida actitud`: `SET_ATTITUDE_TARGET` en GUIDED_NOGPS, con el mismo cálculo de ángulos que el control de Carlos (pitch = −atan(a_adelante/g), roll = atan(a_derecha·cos(pitch)/g), ±`--ang-max`). El empuje es la tasa de ascenso, escalada con `WP_SPD_UP/DN` leídos del Pixhawk.
- Control X-Y relativo al pad (sin posición del dron). Altura del dron desde LOCAL_POSITION_NED, la integral de la `vz` de GLOBAL_POSITION_INT (`vz`, la del dron real), `relative_alt` o VFR_HUD (`--fuente-z`), fija desde el arranque.
- Tasas pedidas cada 2 s y medidas; `--tasa-min` (20 Hz en el dron) impide volar con telemetría lenta.
- **Límite de acercamiento:** en vertical, el dron no se acerca a la plataforma más rápido que v_lim = (h − 5 cm) / 0.7 s. En el compromiso se permite al menos 0.45 m/s para poder tocar; fuera del compromiso, por debajo de 5 cm, obliga a alejarse. Aplica en todas las fases, incluidos los abortos (en Gazebo, a 0.5 Hz, el dron tocó la plataforma durante un aborto). `--sin-limite` no se permite con `--volar`.
- Pad perdido 0.5 s fuera del compromiso, o no visto 1.5 s después de activar: quieto (nivelado con el trim aprendido, altura constante; por debajo de 0.5 m primero sube) y el script pone ALT_HOLD para devolver el control al piloto (desde el 9 nov; sección 8). Telemetría de altura > 0.5 s vieja: aborta el descenso.
- `--al-tocar piloto`: no desarma.
- Calibración, geometría de la cámara, pad (`centro_chico`, `preferir`) y altura de las patas, configurables.

> **Nota de la unión (16 nov 2026):** las secciones 7 y 8 vienen de la rama X-Y del 9–10 nov. Desde el 13 nov la salida actitud usa ωn_xy 1.0 / ζ 0.9 con integral (`--ki-xy 0.3`) y espera la sincronía a 0.40 m (`--h-commit`), no a 20 cm (sección 2.6). El puerto de MAVProxy y la orientación de la cámara son los de `config_dron.json` (14551, arriba de la imagen = cola), no los de 8.2. Los valores vigentes están en el README, secciones 11.8, 12 y 14.

## 7. Seguimiento X-Y de la plataforma (8–9 nov 2026)

La simulación ahora mueve la plataforma en un zigzag horizontal (README, sección 12). Para el dron real lo relevante es el estimador `rel`, que se usa por defecto con `--salida actitud` (`aterrizaje_real.py` no necesita opciones nuevas):

- **Qué mide el dron:** solo la posición relativa del pad (cámara) y su propia actitud (ATTITUDE a 20–50 Hz). Sin GPS no hay velocidad del dron.
- **Qué estima:** posición y velocidad relativas pad − dron y la aceleración de la plataforma. La aceleración horizontal del dron se calcula de la actitud, a_d = −g·R[:2,2]/R[2,2], y entra al filtro como entrada conocida: el filtro "sabe" que el dron se inclinó antes de verlo en la imagen.
- **Qué absorbe:** arrastre aerodinámico, viento y sesgo de nivel del IMU aparecen como una aceleración extra de la plataforma; el feedforward de esa aceleración los compensa (acción integral sin integrador explícito, sin saturación acumulada).
- **Compromiso:** solo con e_xy ≤ 6 cm y deslizamiento lateral ≤ 0.20 m/s; si no se da en 2 s a 20 cm, sube y vuelve a alinear. Con la OV9281 el pad sale de la imagen cerca del contacto si e_xy > ~5 cm.
- **Pad perdido:** sigue la predicción 1 s (velocidad acotada a 0.3 m/s) mientras sube; después se nivela como antes.
- **Ganancias:** ωn_xy 0.8 por defecto (margen ≥ 35° hasta τ = 0.5 s). Tabla en README 12.3; con τ ≤ 0.25 s medida, `--wn-xy 1.2`.
- **Plataforma real:** `tools/exportar_zigzag.py` da los vértices en mm y el perfil t, x, y, v, a para programar la mesa X-Y con el mismo recorrido de la simulación (tramos rectos, trapecio de velocidad, paro en cada vértice).

## 8. Vuelo manual y secuencia autónoma a demanda (9 nov 2026)

**Flujo:** el piloto vuela a mano. Cuando tiene el pad bajo el dron, activa la secuencia con el switch de modos (GUIDED_NOGPS). El dron sigue la plataforma y aterriza solo. Si pierde el pad, se queda quieto y el control vuelve al piloto en ALT_HOLD. Detalle en el README, sección 13.

### 8.1 Configuración del radio (una vez, con el dron desarmado)
Un switch de 3 posiciones en el canal de modos (`FLTMODE_CH`, normalmente 5). Primero mira qué `FLTMODE` activa cada posición: mueve el switch y observa el modo en MAVProxy o Mission Planner. Con la asignación más común (posiciones → FLTMODE1, FLTMODE4, FLTMODE6), en MAVProxy:
```
param set FLTMODE1 0      # STABILIZE (respaldo)
param set FLTMODE4 2      # ALT_HOLD  (vuelo manual y modo al que vuelve el control)
param set FLTMODE6 20     # GUIDED_NOGPS (orden de inicio de la secuencia autónoma)
```
Comprueba que las tres posiciones dan los tres modos antes de volar.

### 8.2 En la Pi
```bash
python3 ~/dron_f450_sim/real/aterrizaje_real.py --freq 0.1 --volar --etiqueta "real zigzag 0.1"
```
El script queda esperando. No termina al devolver el control: espera el siguiente intento. Ctrl+C para salir.

### 8.3 Reglas para el piloto
1. Despegar y volar en ALT_HOLD. Llevar el dron a 1–1.5 m sobre la plataforma, con el pad **debajo y centrado**. Mientras espera, la terminal dice dónde ve el pad y si está `CENTRADO, listo para activar`; quien la vea le avisa al piloto. Con el pad cerca del borde de la imagen y la plataforma alejándose, el dron no lo alcanza y devuelve el control (Gazebo, 10 nov). A 1.5 m, centrado significa a menos de ~30 cm adelante/atrás y ~50 cm a los lados.
2. **Palanca de aceleración al centro** y switch a GUIDED_NOGPS. Mantener la aceleración al centro todo el tiempo: al devolverse el control en ALT_HOLD, una palanca baja hace descender al dron.
3. Para cancelar en cualquier momento: mover el switch a ALT_HOLD (o STABILIZE).
4. **Si pierde el pad a menos de 0.5 m** de la plataforma, primero sube solo a 0.5 m (máximo 3 s) y luego devuelve el control, salvo que recupere el pad en el camino.
5. **Aviso en la terminal `CONTROL DEVUELTO AL PILOTO`:** el dron está en ALT_HOLD y mantiene la altura, **pero sin GPS deriva en horizontal** (en simulación, ~20 cm en 2 s). Corregir con las palancas de inmediato.
6. **Para reintentar:** switch a ALT_HOLD y otra vez a GUIDED_NOGPS. El script responde solo al cambio de modo; mientras el switch se quede en GUIDED_NOGPS no se reactiva.
7. **Después del contacto:** el dron queda nivelado y empujando hacia abajo. Desarmar desde el radio.

### 8.4 Orden de pruebas
1. **Sin hélices** (armado en el banco), con el script en `--volar`: activar con el switch y tapar la cámara. A los ~3.5 s (en el piso está a menos de 0.5 m, así que primero "sube") debe salir `CONTROL DEVUELTO AL PILOTO (ALT_HOLD)` en la terminal y el modo debe cambiar en el radio/GCS. Si se activa con la cámara ya tapada, el traspaso llega a los 1.5 s (`--t-buscar`).
2. **Con hélices, plataforma quieta:** activar a ~1 m con el pad debajo, sin dejarlo aterrizar. Cancelar con el switch y practicar la devolución tapando la cámara con la mano.
3. **Aterrizaje con la plataforma quieta.** Luego vertical 0.1 Hz, zigzag a 0.05 m/s, zigzag a 0.10 m/s (sección 7).
