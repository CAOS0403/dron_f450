# F450 real: datos para la simulación (Gazebo Harmonic + ArduPilot SITL)

**Fecha:** 2026-11-03. **Preparado por:** Carlos Ortiz.

**Cómo se reunió:** con lecturas por MAVLink desde la Pi (`udpin:127.0.0.1:14551`). No se cambió ningún parámetro y no se armó nada. El reloj de la Pi está mal (sin NTP: marcaba 22-oct). La Pixhawk no tiene reloj, así que sus logs no tienen hora real.

Los scripts de medición y sus salidas están en `mediciones/`.

**Etiquetas de origen:**
- **[P]** leído del Pixhawk.
- **[A]** de un archivo.
- **[M]** medido.
- **[E]** estimado o inferido.

**Confianza:** alta, media o baja.

---

## 1. Parámetros del Pixhawk

- Archivo: **`f450.param`**, con 973 de 973 parámetros, en formato MAVProxy `NOMBRE valor`. **[P]**, alta.
- Firmware: **ArduCopter V4.7.1 (git dbe79216)**, ChibiOS d103983f, placa Pixhawk1 (`00330028 3133510D 38393337`), QUAD/X. **[P]**, alta.
- Comparé contra la copia que MAVProxy guardó el 20-oct (`mav.parm`). Solo difieren por redondeo y en `MAV1_*`, que pasó de 0 a 4. Ese cambio es la tasa de stream que pide MAVProxy (`streamrate`), no un cambio del equipo.

En ArduCopter 4.7 varios nombres cambiaron respecto a la lista pedida. Abajo pongo el nombre real.

| Pedido | Parámetro en 4.7.1 | Valor | Unidad | Origen / confianza |
|---|---|---|---|---|
| GUID_OPTIONS | GUID_OPTIONS | 0 | bitmask | [P] alta. Con 0, el `thrust` de SET_ATTITUDE_TARGET se toma como tasa de subida, no como empuje. |
| GUID_TIMEOUT | GUID_TIMEOUT | 3 | s | [P] alta |
| WP_SPD_UP | WP_SPD_UP | 2.5 | m/s | [P] alta (en 4.7 la unidad es m/s) |
| WP_SPD_DN | WP_SPD_DN | 1.5 | m/s | [P] alta |
| FS_GCS_ENABLE | FS_GCS_ENABLE | 0 | — | [P] alta (desactivado) |
| MOT_THST_HOVER | MOT_THST_HOVER | 0.6875 | 0..1 | [P] alta como lectura; **baja como dato físico**. Nunca hubo un vuelo estacionario que lo aprendiera (MOT_HOVER_LEARN=2). No usarlo como empuje de hover del modelo. |
| ATC_INPUT_TC | ATC_INPUT_TC | 0.1 | s | [P] alta |
| ATC_ANG_RLL_P | ATC_ANG_RLL_P | 4.5 | 1/s | [P] alta |
| ATC_ANG_PIT_P | ATC_ANG_PIT_P | 4.5 | 1/s | [P] alta |
| ATC_RAT_RLL_P/I/D | igual | 0.135 / 0.135 / 0.0036 | — | [P] alta. FLTT=20, FLTD=20, FLTE=0 (Hz) |
| ATC_RAT_PIT_P/I/D | igual | 0.135 / 0.135 / 0.0036 | — | [P] alta. FLTT=20, FLTD=20, FLTE=0 (Hz) |
| ATC_ACCEL_R_MAX | **ATC_ACC_R_MAX** | 1100 | deg/s² [E] | [P] alta en el valor; unidad media. Equivale al default antiguo de 110000 cdeg/s². |
| ATC_ACCEL_P_MAX | **ATC_ACC_P_MAX** | 1100 | deg/s² [E] | [P] alta en el valor; unidad media |
| PSC_VELZ_P | **PSC_D_VEL_P** | 5 | — | [P] alta |
| PSC_ACCZ_P / I | **PSC_D_ACC_P / PSC_D_ACC_I** | 0.05 / 0.1 | — | [P] alta |
| INS_GYRO_FILTER | INS_GYRO_FILTER | 20 | Hz | [P] alta. Notch desactivados (INS_HNTCH_ENABLE=0, INS_HNTC2_ENABLE=0). |
| EK3_SRC1_POSXY | EK3_SRC1_POSXY | 3 (GPS) | — | [P] alta. **No hay GPS conectado.** |
| EK3_SRC1_VELXY | EK3_SRC1_VELXY | 3 (GPS) | — | [P] alta |
| EK3_SRC1_POSZ | EK3_SRC1_POSZ | 1 (barómetro) | — | [P] alta |
| ARMING_CHECK | **ARMING_SKIPCHK** (sustituye a ARMING_CHECK en 4.7) | 0 | bitmask | [P] alta. 0 = no se salta ningún chequeo. |

Otros parámetros que importan para el modelo, todos **[P]**:

- **Lazo:** SCHED_LOOP_RATE=400 Hz; IMU con fast sampling a 8 kHz/1 kHz. ANGLE_MAX no aparece en la lista; el límite lo pone el script.
- **Motores:** MOT_PWM_MIN/MAX = 1017/2021; MOT_SPIN_ARM/MIN/MAX = 0.10/0.15/0.95; MOT_THST_EXPO=0.65; ATC_RATE_FF_ENAB=1.
- **Yaw:** ATC_RAT_YAW_P/I/D = 0.18/0.018/0.
- **Piloto:** PILOT_SPD_UP=2.5 m/s; PILOT_SPD_DN=0 (usa el mismo valor que UP).
- **Batería:** **BATT_MONITOR=0**, la Pixhawk no mide la batería.
- **Modos del radio:** **FLTMODE1..6 = 0, todos STABILIZE**, con FLTMODE_CH=5. Con eso el radio no puede pasar a GUIDED_NOGPS, aunque `precland.py --fly` cuenta con eso.
- **Logs:** LOG_DISARMED=2, que no registra desarmado mientras hay USB conectado. LOG_BITMASK=180222.

## 2. Altura del dron sin GPS

Dron quieto en la mesa, Pixhawk por USB, 60 s de escucha pasiva sin pedir tasas. Salida en `mediciones/alt_still_60s.txt`. Todo es **[M]** con confianza alta. Convención: positivo = hacia arriba.

| Mensaje | ¿Llega? | Frecuencia | Altura: media ± sd (mín..máx) | Vel. vertical: media ± sd |
|---|---|---|---|---|
| LOCAL_POSITION_NED | **NO** | — | — | — |
| GLOBAL_POSITION_INT | sí | 4.00 Hz | `relative_alt` −0.261 ± 0.121 m (−0.595..+0.055) | −0.0028 ± 0.0120 m/s |
| VFR_HUD | sí | 4.00 Hz | `alt` −0.030 ± 0.000 m (constante) | `climb` −0.0033 ± 0.0161 m/s |

- **Por qué no llega LOCAL_POSITION_NED:** el EKF no tiene origen sin GPS. **[E]**, confianza media.
- **Estado del EKF:** `EKF_STATUS_REPORT.flags = 0xa7`. Significa actitud, vel. horizontal, vel. vertical, pos. vertical absoluta y `CONST_POS_MODE`. No hay posición horizontal.
- **La única altura útil es `relative_alt`**, que sale del barómetro. En reposo se movió 0.65 m de pico a pico en 60 s.
- **La deriva del barómetro en los logs es todavía mayor:** BAlt varía entre ±1 y ±3 m en sesiones en el piso.
- **VFR_HUD.alt es AMSL sin origen** y queda fija en −0.03 m. No sirve.
- **Los 4 Hz son la tasa de stream de MAVProxy.** Cuando corre `fc.py`, pide ATTITUDE a 50 Hz.

## 3. Cámara

### 3.1 Calibración vigente

- Archivo: **`calibracion/calib.npz`**, más una copia legible en `calib.json`. Fecha 2026-11-03. **[A]**, alta.
- **Resolución de calibración:** 1280 × 800.
- **Imágenes usadas:** 40, en un tablero 9×6 de esquinas internas con cuadros de 25 mm. RMS 0.121 px.
- **Cobertura:** la columna derecha y la esquina superior derecha de la imagen quedaron con pocas muestras.

```
K = [[1125.6554,    0.0,     620.7464],
     [   0.0,    1127.5714,  441.6546],
     [   0.0,       0.0,       1.0   ]]
dist (k1, k2, p1, p2, k3) = [-0.463287, 0.292941, -0.000500, -0.000356, -0.107965]
```

### 3.2 Configuración del script (`camstream.Camera`)

**[A]** y comprobado en la Pi **[M]**:

| Dato | Valor |
|---|---|
| Resolución | 1280 × 800. El sensor trabaja en su modo 1280×800 de 10 bits sin recorte (`ScalerCrop` 8,8,1280,800). |
| Formato | YUV420 de picamera2; se usa solo el plano Y (gris de 8 bits). La OV9281 es monocromática. |
| fps pedidos | 60 (`FrameRate: 60`, con FrameDurationLimits = 16 657 µs) |
| Exposición | **Automática.** El script no fija ni ExposureTime ni ganancia ni AeEnable. |
| Ganancia | **Automática** |
| Modo de AE | El de libcamera por defecto, con el tuning `ov9281_mono.json` |

### 3.3 Medido en la Pi

Script `mediciones/cam_bench.py`, 600 cuadros, misma configuración. Todo es **[M]**.

| Dato | Sin marcador | Con marcadores (ID2 en 590 cuadros, ID1 en 33) |
|---|---|---|
| fps reales (SensorTimestamp) | 60.00, sd 0.009 ms, 0 cuadros perdidos | 60.00, 0 cuadros perdidos |
| Exposición elegida por el AE | 6 225–6 894 µs | 14 994 µs, la escena estaba más oscura |
| Ganancia analógica | 1.00 | 1.06–1.125 |
| `detectMarkers` | 5.5 ± 0.4 ms | **12.2 ± 1.0 ms** (p95 14.5) |
| `solvePnP` (IPPE_SQUARE, todos los IDs) | — | **0.11 ± 0.02 ms** |
| Latencia sensor → arreglo en Python | 9.9 ± 0.7 ms | 9.9 ± 0.7 ms |
| **Latencia sensor → resultado** | 16.1 ± 0.9 ms | **22.8 ± 1.3 ms** (p95 25.3, máx. 28.7) |
| Frecuencia del lazo real de `precland.py` (de sus CSV) | — | **48–59 Hz** (mediana de dt entre 17 y 21 ms) |

- **Lazo real:** el último dato incluye dibujo y video, que el benchmark no tiene. Viene de 6 sesiones del 20 y 22-oct. Confianza alta; la resolución es de 1 ms porque el CSV guarda `t` con 3 decimales.
- **Qué marca SensorTimestamp:** no verifiqué si es el inicio de la exposición o el de la lectura del sensor. Si es el inicio de la exposición, la latencia real desde el centro de la exposición es unos ms menor. Confianza media.
- **El tiempo de detección depende de la escena:** cuántos marcadores hay, su tamaño en la imagen y el contraste.

## 4. Respuesta de actitud

**Logs encontrados.** La SD tiene 172 logs, ninguno con fecha válida. Descargué y revisé del 137 al 172. Solo dos son pruebas mandadas desde la Pi en GUIDED_NOGPS:

| Archivo | Qué es | Confianza |
|---|---|---|
| `logs_bin/168_banco_escalones_5deg.bin` (log 168) | `bench_test.py --spin`: escalones de ±5° en roll y pitch, armado, motores girando, sin hélices | alta |
| `logs_bin/169_banco_aruco_precland.bin` (log 169) | `precland.py --bench --sin-helices`: el ArUco manda roll/pitch, empuje fijo 0.30, GUID_OPTIONS=8 temporal | alta |

**Horas de los escalones (log 168).** No hay reloj; los tiempos son segundos desde el arranque de la Pixhawk. Lo que se ve en ATT.DesRoll/DesPitch:

| t [s] | Comando |
|---|---|
| 428.5 | Entra en GUIDED_NOGPS |
| 431.1 | roll +5° |
| 432.6 | roll −5° |
| 434.1 | nivel |
| 435.6 | pitch −5° |
| 437.1 | pitch +5° |
| 438.6 | nivel |
| 440.0 | desarmado y STABILIZE |

- **Duración de cada escalón:** sale de unos 1.5 s, aunque el script usa 2.0 s por defecto. No sé con qué argumentos se corrió.
- **Qué se mandó:** SET_ATTITUDE_TARGET a unos 20 Hz, con cuaternion de actitud, tasas ignoradas, yaw fijo y `thrust` probablemente 0.6 (el default del script).
- **Fecha:** el pitch en reposo es −5.42°, de antes de calibrar el nivel de la placa el 20-oct. Probablemente es del 2026-10-20. **[E]**, media.

**El log 169** coincide con el `mav.tlog` de MAVProxy. Por la hora de la Pi, estuvo armado de 19:51:37 a 19:53:07 y de 19:59:07 a 20:02:07 el 2026-10-20; en el log son 583.6–674.0 s y 1033.0–1214.0 s. Las duraciones, 90 s y 181 s, coinciden.

**Qué muestran ATT y RATE en el banco** (`mediciones/step_168.txt`, log a 10 Hz mientras estaba armado):

- **ATT.DesRoll / DesPitch:** es el objetivo ya suavizado por ArduCopter. Ante un escalón de 5° sube a 2.0° a los ~0.1 s, a 3.4° a los ~0.2 s, a 4.65° (93 %) a los ~0.4 s y a 4.99° a los ~0.8 s. Es el efecto del moldeado de entrada con ATC_INPUT_TC=0.1 s. **Es el único dato del banco que sirve tal cual para el modelo:** cómo el autopiloto convierte el comando en referencia.
- **ATT.Roll / Pitch:** el ángulo real no se mueve, porque el dron está apoyado. Roll queda en −0.22° y pitch en −5.42° todo el tiempo. **No hay respuesta de la planta.**
- **RATE.RDes / PDes:** es la tasa que pide el lazo de ángulo. RDes llega a unos +27 °/s al empezar el escalón de roll. PDes queda fija en +24.4 °/s: es 4.5 × 5.42°, el lazo intentando corregir el pitch de −5.4° que nunca se corrige.
- **RATE.R / P:** el giro medido es ~0 (±0.2 °/s).
- **ROut / POut:** crecen sin parar, porque el integrador se carga al no haber movimiento.
- **AOut:** el empuje sube hasta 1.0. Con GUID_OPTIONS=0, un `thrust` de 0.6 es una orden de subir; el dron no sube y el lazo de altura satura. Por eso RCOU llega a ~1970 µs. **[E]** en la causa, confianza alta.

**Conclusión:** estos logs sirven para comprobar signos, mezcla de motores y el moldeado del objetivo. **No sirven para identificar la dinámica de actitud** (constante de tiempo, sobrepaso, ancho de banda). Para eso hace falta un vuelo.

**Vuelo estacionario manual: PENDIENTE.** Requiere hélices y armar; no se hizo. Varios logs están armados en STABILIZE con el acelerador del radio hasta 2000 (145, 151, 166, 167, 172). Con la deriva del barómetro no puedo confirmar que alguno sea un vuelo.

## 5. Script de control (referencia)

**Archivos** en `codigo/`:
- `mav/precland.py`: programa principal.
- `mav/pdff.py`: lazo PD+FF y `cam_to_level`.
- `mav/fc.py`: interfaz MAVLink.
- `mav/bench_test.py`: prueba de escalones.
- `aruco/camstream.py`: cámara y video.
- `aruco/calibrate.py`: calibración.
- `mav/mavproxy_start.sh` y `mav/mavproxy.service`.

Todo lo que sigue es **[A]**, confianza alta, salvo donde se indica.

**Ganancias** (`precland.py`, por defecto):
- kp = 1.2 1/s² y kd = 0.8 1/s, en `a_cmd = kp·e + kd·ė + a_ff`.
- `a_ff` = 0: el feedforward existe en `PDFF.update` pero `precland.py` no lo usa.
- Con estas ganancias salen unos 0.7° por cada 0.1 m de error.

**Filtro derivativo:**
- Filtro exponencial sobre la derivada numérica: `ė += α·(raw − ė)` con **α = 0.3**.
- La derivada se reinicia a 0 si pasan más de 0.2 s (`max_dt`) entre muestras.

**Frecuencia del lazo:**
- La marca la cámara: un ciclo por cuadro, 48–59 Hz medidos.
- SET_ATTITUDE_TARGET se manda en cada ciclo.

**Límite de ángulo:**
- `--max-deg` = **8°** en roll y pitch. `PDFF` usa 10° por defecto, pero `precland.py` pasa 8.
- El yaw se fija al rumbo que tenía el dron al primer envío.

**De aceleración a ángulo:**
- `pitch = −atan2(a_adelante, g)`.
- `roll = atan2(a_derecha·cos(pitch), g)`.
- Después se recorta a ±8°.

**Error de posición:** sale de `cam_to_level(tvec, roll, pitch, cam_yaw=0)`, en el marco nivelado [adelante, derecha, abajo]. Usa la imagen con arriba = nariz y quita la inclinación medida (ATTITUDE).

**Marcador objetivo:** si ve los dos, usa el más chico. Lados en el código: ID1 = 0.18 m e ID2 = 0.05 m, DICT_4X4_50.

**Empuje:**
- Con GUID_OPTIONS=0, `thrust` es una tasa de subida: 0.5 mantiene la altura, más de 0.5 sube y menos de 0.5 baja.
- Cuando está centrado (|e| < 0.10 m) manda `--descend`. **Su default es 0.5, así que por defecto no baja**; hay que pasar `--descend 0.4` o similar.
- La escala es (thrust − 0.5)·2 × velocidad máxima. `fc.py` dice que esa velocidad es PILOT_SPD_UP/DN. Recuerdo que ArduCopter usa la de navegación (WP_SPD_UP = 2.5 y WP_SPD_DN = 1.5 m/s), pero **no lo comprobé en el código de ArduCopter**. **Por verificar** en `GCS_MAVLink_Copter.cpp`. Con WP_SPD_UP = 2.5, `thrust` 0.4 equivaldría a bajar a 0.3 m/s.
- En banco (`--bench`), GUID_OPTIONS pasa temporalmente a 8 y `thrust` es empuje directo 0..1 (0.30 por defecto).

**Si se pierde el marcador:**
- En el mismo cuadro manda roll = pitch = 0 y thrust 0.5: nivelado y mantener altura.
- Tras `--lost-timeout` (0.3 s) sin verlo, reinicia el PD (derivada en 0).
- Si el script deja de mandar, ArduCopter nivela y mantiene altura a los GUID_TIMEOUT = 3 s.

**Modos:**
- **Prueba** (por defecto): calcula y muestra, pero no manda nada.
- **`--fly`**: manda solo mientras la Pixhawk está en GUIDED_NOGPS. Nunca arma ni cambia de modo; el piloto entra y sale desde el radio. Hoy eso no es posible, porque todos los FLTMODE son STABILIZE (ver sección 1).
- **`--bench --sin-helices`**:
  1. Respalda GUID_OPTIONS y ATC_RAT_{RLL,PIT,YAW}_I.
  2. Los pone en 8 y 0.0001.
  3. Pasa a GUIDED_NOGPS, arma y mantiene el empuje fijo.
  4. Al salir desarma, vuelve a STABILIZE y restaura los valores (respaldo en `logs/bench_params_backup.json`).

**Salidas de MAVProxy** (`mavproxy_start.sh`): `--master` el USB de la Pixhawk, `--baudrate 115200`.
- `udp:127.0.0.1:14551`: scripts locales, que se conectan con `udpin:127.0.0.1:14551`.
- `udp:192.168.137.1:14550`: GCS en la laptop por cable.
- `udpbcast:10.42.0.255:14550`: GCS por la red Wi-Fi `dron-pi`.
- **Ninguna queda libre.** Solo un proceso puede escuchar en la 14551 y la usan `fc.py` y `precland.py`. Para un segundo script habría que agregar, por ejemplo, `--out=udp:127.0.0.1:14552`. Es un cambio en la Pi, no en la Pixhawk, y no está hecho.

**Detalle para la Pi:** al arrancar la Pixhawk, MAVProxy a veces se engancha al puerto del bootloader (`PX4_BL_FMU`) y no recibe nada. Se arregla con `systemctl --user restart mavproxy`; así fue hoy.

---

## PENDIENTES

| # | Dato | Cómo obtenerlo |
|---|---|---|
| 1 | `t_cam_m`: posición del lente respecto a la Pixhawk [adelante, derecha, abajo] | Cinta métrica desde el centro de la Pixhawk (el IMU está aproximadamente en su centro) hasta el centro del lente, sobre los ejes del dron. En metros, con precisión de ±5 mm. Foto de cada medida. |
| 2 | `alt_patas_m` | Dron apoyado en sus patas sobre una superficie plana: medir la altura del lente sobre el piso y la del centro de la Pixhawk sobre el piso. |
| 3 | Pad: lados reales y si ID2 está anidado | Medir con regla el lado del **cuadro negro** (no de la hoja) de ID1 y de ID2. Si el ID2 no está dentro del ID1, medir la distancia entre sus centros (adelante, derecha). |
| 4 | `arriba_imagen` confirmado físicamente | El código supone que la parte de arriba de la imagen apunta a la nariz; la prueba de signos del 20-oct salió bien (97 %). Tomar una foto del montaje de la cámara que muestre el cable plano y la nariz. |
| 5 | Respuesta real de actitud | **Requiere hélices y armar: no se hace sin tu decisión.** Hacer un vuelo estacionario manual de 1–2 min en STABILIZE o ALT_HOLD, con varios toques bruscos de roll y pitch en el stick. Luego bajar el .bin con `mediciones/logs_list.py --get N`. Antes conviene anotar la hora y el número de log. |
| 6 | MOT_THST_HOVER real | Sale del mismo vuelo (CTUN.ThO en hover, o el valor aprendido después del vuelo). |
| 7 | Escala del `thrust` en GUIDED_NOGPS (WP_SPD vs PILOT_SPD) | Revisar `handle_set_attitude_target` en el código de ArduCopter 4.7.1, o probarlo en SITL con `thrust` 0.4 y leer la velocidad vertical. |
| 8 | Duración real de los escalones del log 168 | No se sabe con qué argumentos se corrió `bench_test.py`. Si importa, repetir la prueba (arma motores, sin hélices) y anotar la hora. |
| 9 | Hora exacta de los logs | La Pixhawk no tiene reloj y la Pi tampoco tiene NTP. Para las próximas pruebas, anotar a mano el número de log y la hora. |
| 10 | Código del Arduino de la plataforma | No está en la Pi ni en Descargas. Pedírselo a Francisco o buscarlo en su laptop. |
| 11 | Fotos del montaje | Tomarlas: vista superior (nariz, cámara, Pixhawk), vista lateral (altura de patas y lente) y el pad con regla. |
| 12 | Modos del radio | FLTMODE1..6 = STABILIZE. Para `--fly` hace falta asignar GUIDED_NOGPS (modo 20) a una posición del switch. **Es un cambio de parámetro: no lo hice.** |

## JSON para la configuración de Alberto

```json
{
  "camara": {
    "ancho": 1280,
    "alto": 800,
    "fps": 60,
    "formato": "YUV420 (se usa el plano Y, gris 8 bits; sensor mono OV9281)",
    "exposicion_us": "auto (AE de libcamera; medido 6225-6894 us con buena luz, 14994 us con poca luz)",
    "ganancia": "auto (medido 1.00-1.125 analógica)",
    "calibracion": "calib.npz",
    "resolucion_calibracion": [1280, 800],
    "arriba_imagen": "adelante (nariz)",
    "t_cam_m": "PENDIENTE"
  },
  "dron": {
    "alt_patas_m": "PENDIENTE"
  },
  "pad": {
    "lado_grande_m": 0.18,
    "lado_chico_m": 0.05,
    "centro_chico_m": "PENDIENTE"
  },
  "mavlink": {
    "url": "udpin:127.0.0.1:14551",
    "baud": 115200
  }
}
```

**Notas del JSON:**
- `lado_grande_m` y `lado_chico_m` son los valores del código (`precland.py`), no medidos. Confirmar con regla (pendiente 3).
- `centro_chico_m` queda PENDIENTE porque no sé si el ID2 está anidado; si lo está, va `null`.
- `baud` es el `--baudrate` de MAVProxy. Por USB CDC no limita la velocidad real.
- `url` es la salida para scripts en el dron real. En SITL, Alberto usará la suya.

## Archivos para enviar

| Archivo | Estado |
|---|---|
| `f450.param` | listo |
| `calibracion/calib.npz` y `calib.json` | listos |
| `logs_bin/168_banco_escalones_5deg.bin` | listo |
| `logs_bin/169_banco_aruco_precland.bin` | listo |
| .bin de vuelo estacionario | **PENDIENTE** (pendiente 5) |
| Fotos del montaje | **PENDIENTE** (pendiente 11) |
| Código del script | listo, en `codigo/mav/` y `codigo/aruco/` |
| Código del Arduino | **PENDIENTE** (pendiente 10) |
| Mediciones y scripts de medición | `mediciones/` |
