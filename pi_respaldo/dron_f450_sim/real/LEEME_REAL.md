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

Copiar la carpeta `dron_f450_sim` completa a la Pi (por ejemplo a `~/dron_f450_sim`). **No correr `install.sh`**: es para la VM con Gazebo. En la Pi solo hace falta lo que el control de Carlos ya usa: Python 3 con NumPy, OpenCV con el módulo `aruco`, `pymavlink` y `picamera2`. El script de control importa Gazebo solo en la simulación, así que corre en la Pi sin él. Comprobación rápida:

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
| Ganancias X-Y | Kp 1.2, Kd 0.8, ±8° | **Kp 0.64, Kd 1.6** (ωn 0.8, ζ 1.0), ±8°. Ver 1.1 |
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

Con el barómetro, el ruido engaña a la sincronía: la mitad de los contactos caen con la plataforma bajando. Con la integral de la `vz` el resultado es igual al del sensor ideal. El modelo de barómetro del arnés es una aproximación (deriva con constante de tiempo de 3 s); el paso 2 de la sección 4 mide la deriva real de las dos fuentes en el dron.

### 2.2 Tasa de la telemetría

MAVProxy publica a 4 Hz (`MAV1_*` = 4). A 4 Hz la telemetría llega con hasta 0.25 s de edad, cerca del límite de aborto (`--t-tel-max 0.3`). El script pide 50 Hz con `SET_MESSAGE_INTERVAL` y **lo repite cada 2 s**. Un `REQUEST_DATA_STREAM` de MAVProxy o de Mission Planner puede volver a poner los mensajes a la tasa del stream, así que pedirlo una sola vez no es suficiente. Al arrancar, el script mide la tasa real y **no vuela si es menor que 20 Hz** (`"tasa_min_hz"`). `prueba_camara.py --mav` muestra la tasa.

### 2.3 Lista

- [x] Calibración (`calib.npz`), `t_cam_m` [0, 0, 0.10], `alt_patas_m` 0.15, pad anidado (lado chico 0.02, `centro_chico_m` null), `fuente_z` vz.
- [ ] **Orientación de la cámara:** lo alto de la imagen apunta al lado del botón de inicio. El config supone que ese lado es la nariz, porque la prueba de signos de Carlos del 20 oct salió bien (97 %) con esa suposición. Confirmarlo con `prueba_camara.py`: el pad hacia la nariz debe aumentar "adelante".
- [ ] **Pad impreso:** medir con regla el lado del cuadro negro del ID 1 (18 cm) y del ID 2 (2 cm), y confirmar que salió del PDF del paquete (el ID 2 en la celda (2, 2), con la misma orientación).
- [ ] **MAVProxy en la Pi:** agregar `--out=udp:127.0.0.1:14552` a `mavproxy_start.sh` y reiniciar con `systemctl --user restart mavproxy`. La 14551 la usan `fc.py` y `precland.py`. Es un cambio en la Pi, no en el Pixhawk.
- [ ] **Modos del radio:** FLTMODE1 a 6 están en STABILIZE, así que el radio no puede pasar a GUIDED_NOGPS. Ni `precland.py --fly` ni `aterrizaje_real.py --volar` pueden funcionar así. Propuesta (cambio de parámetros, decisión del equipo): una posición del switch en GUIDED_NOGPS (modo 20), otra en ALT_HOLD (2) y otra en STABILIZE (0). Así se sale de GUIDED_NOGPS a un modo en que el piloto controla.
- [ ] **Exposición:** el config fija 4 ms con ganancia 2. Con exposición automática y poca luz, la cámara eligió 15 ms; a 30°/s de giro eso son ~9 px de barrido. Revisar las imágenes en la Flight Cage (`prueba_camara.py --guardar 5`) y ajustar la ganancia.
- [ ] **Alimentación de la Pi:** registró bajo voltaje desde el arranque (`get_throttled = 0x50000`: hubo bajo voltaje y hubo reducción de frecuencia). Con la CPU frenada, la detección se alarga. Revisar con `vcgencmd get_throttled` después de cada prueba; debe dar `0x0`.
- [ ] **Pixhawk:** `GUID_OPTIONS = 0` (el script lo verifica). `FS_GCS_ENABLE = 0` y `BATT_MONITOR = 0`: no hay failsafe de enlace ni de batería. Con la LiPo 3S de 2200 mAh, llevar el tiempo de vuelo a mano. Si el script muere, ArduCopter nivela y mantiene altura a los `GUID_TIMEOUT` = 3 s, pero sin GPS el dron deriva: el piloto debe tomar el control.
- [ ] **Escala del `thrust`:** verificada en el código de ArduCopter (`handle_message_set_attitude_target`): con `GUID_OPTIONS = 0`, `(thrust − 0.5)·2·WP_SPD_UP` al subir y `(0.5 − thrust)·2·WP_SPD_DN` al bajar. Con el F450: 2.5 m/s y 1.5 m/s. No es `PILOT_SPD` como dice `fc.py`. El script lee `WP_SPD_UP/DN` del Pixhawk. (Pendiente 7 de Carlos.)

## 3. Ensayo en Gazebo (recomendado antes del dron)

El mismo modo corre en SITL. Así se prueba la cadena completa en GUIDED_NOGPS sin arriesgar el dron:

```bash
# terminal 3, SITL con la vertical del F450 (barometro con ruido y deriva, EKF sin vz de GPS):
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console -w \
    --add-param-file=$HOME/dron_f450_sim/sitl/f450_realismo.parm
# en MAVProxy:  mode guided / arm throttle / takeoff 2 / position 1.5 0 0
/usr/bin/python3 ~/dron_f450_sim/scripts/aterrizaje_pd_ff.py --salida actitud --estimador armonico \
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
2. **Banco, con el Pixhawk conectado** (con la salida 14552 de MAVProxy ya agregada):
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
- Pad perdido > 0.3 s: nivelado y altura constante. Telemetría de altura > 0.3 s vieja: aborta el descenso.
- `--al-tocar piloto`: no desarma.
- Calibración, geometría de la cámara, pad (`centro_chico`, `preferir`) y altura de las patas, configurables.
