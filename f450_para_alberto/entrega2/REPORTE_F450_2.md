# F450 real (2): banco de cámara y Pixhawk, y grabador de vuelo

**Fecha:** 2026-11-06, de 16:29 a 16:52 (hora de la laptop, CST). **Preparado por:** Carlos Ortiz.

**Cómo se hizo:** por SSH desde la laptop a la Pi (`ssh pi`, por cable), **sin nadie junto al dron**. Por eso no se hizo ninguna prueba que pida mover el pad, inclinar el dron, medir con cinta, desconectar el USB, cortar la energía o mover el radio. Cada una está marcada abajo como **NO HECHA**, con el motivo.

**Cumplimiento de las reglas:**
- No se cambió ningún parámetro del Pixhawk.
- No se armó nada, no se cambió de modo y no había hélices.
- Durante las pruebas no se modificó el servicio de MAVProxy ni se instaló ningún servicio. **Después, con el OK de Carlos (16:53),** se agregaron las salidas 14552 y 14553 a MAVProxy y se instaló el servicio del grabador (sección "Cambios hechos con el OK de Carlos").
- No se borró ni se sobrescribió ningún log.

**Reloj:** la Pi no tiene NTP. Marcaba 22-oct 18:5x mientras en la laptop eran 16:3x del 6-nov. Cada salida trae las dos horas.

**Etiquetas de origen:**
- **[P]** leído del Pixhawk.
- **[A]** de un archivo.
- **[M]** medido.
- **[E]** estimado o inferido.

**Confianza:** alta, media o baja.

> **Hallazgo principal: la alimentación de la Pi no alcanza.**
> - Al encender la cámara en C2, la Pi se reinició sola (~16:33; volvió a las 16:38).
> - Aun sin cámara, el kernel registra **"Undervoltage detected" cada 20–60 s**.
> - Por eso **no repetí ninguna prueba con cámara**. Un corte así ya borró la configuración de red el 22-oct y puede dañar la SD.
>
> El grabador de MAVLink sí funciona con esta alimentación (sección D).

---

## A. Preparación

### A1. Paquete

| Dato | Valor | Origen / confianza |
|---|---|---|
| ¿Estaba `~/dron_f450_sim` en la Pi? | **No.** Lo copié del zip que mandó Alberto (`dron_f450_sim.zip`, README del 4-nov 20:40, `aterrizaje_real.py` del 4-nov 20:39). | [M] alta |
| `import numpy, cv2, pymavlink, picamera2` | **OK.** numpy 2.2.4, OpenCV 4.10.0, pymavlink 2.4.50 | [M] alta |
| `python3 real/aterrizaje_real.py --help` | **OK.** Sale el texto de ayuda (275 líneas, exit 0). | [M] alta |
| Salida de MAVProxy 14552 | **No existe.** `mavproxy_start.sh` solo tiene 14551 (scripts locales), 192.168.137.1:14550 y udpbcast 10.42.0.255:14550. Todo se corrió en **udpin:127.0.0.1:14551**, con `fc.py` y `precland.py` detenidos (regla 3). | [A] alta |

Salida completa: `salidas_prueba/A1_preparacion.txt`.

### A2. Alimentación y `get_throttled`

| Momento (hora laptop) | `get_throttled` | EXT5V | Origen / confianza |
|---|---|---|---|
| Antes de las pruebas de cámara, 16:30 (uptime 427 s) | `0x50000` | 4.833 V | [M] alta |
| Justo después del reinicio solo, 16:38 | **`0x50005`** (bajo voltaje y throttling **en ese momento**) | 4.858 V | [M] alta |
| Al terminar, 16:49 (uptime 631 s) | `0x50000` | 4.825 V | [M] alta |

Qué significan los bits:
- `0x50000`: hubo bajo voltaje (bit 16) y throttling (bit 18) desde el arranque.
- `0x5`: los mismos, pero en ese momento.

Lo demás que medí:
- **Avisos del kernel:** en 10 min de uptime, `dmesg` tiene 19 pares "Undervoltage detected!" → "Voltage normalised", con 2 a 8 s entre uno y otro. Pasó en reposo y con el grabador corriendo. **[M]**, alta.
- **Fuente:** se negoció a **3000 mA** (`/proc/device-tree/chosen/power/max_current`). `usb_max_current_enable=0`, así que los USB de la Pi, incluido el Pixhawk, quedan limitados a 600 mA en total. **[M]**, alta.
- **El Pixhawk se alimenta del USB de la Pi en el banco.** Lo deduzco de que se reinició junto con la Pi y MAVProxy volvió a conectarse. **[E]**, media.
- **Con qué se alimenta la Pi: NO LO SÉ.** Desde SSH no se ve. **Carlos debe anotarlo:** fuente, cable y si es el BEC del dron o una fuente de pared.

Salida completa: `salidas_prueba/A2_throttled.txt`.

---

## B. Cámara y pad: NO HECHA

B1 a B5 piden una persona junto al dron: regla, mover el pad, cinta métrica y la iluminación de la Flight Cage.

Además, la cámara reinicia la Pi con la alimentación actual (A2). No hay datos nuevos de lados del pad, orientación, distancias, rendimiento ni exposición. Lo vigente sigue siendo el REPORTE_F450.md del 3-nov y la `config_dron.json` de Alberto, que tiene marcados con VERIFICAR estos datos:
- `arriba_imagen`;
- `lado_chico_m = 0.02`;
- exposición de 4000 µs con ganancia 2.

---

## C. Pixhawk conectado (sin hélices, desarmado, quieto)

### C1. `tools/medir_altura.py --mav udpin:127.0.0.1:14551 --segundos 60`

**Condiciones:** 16:31 (hora laptop). Dron quieto en la mesa y desarmado. El STATUSTEXT solo dijo `PreArm: Hardware safety switch`.

Parámetros leídos al arrancar:
- `EK3_SRC1_VELZ = 3` (GPS) **[P]**, alta. **No hay GPS:** sin él, la vz del EKF sale del barómetro y del IMU. **[E]**, media.
- `EK3_SRC1_POSZ = 1` (barómetro) **[P]**, alta.

**Tasas:**
- GLOBAL_POSITION_INT: **50 Hz** en la ventana final. Llegaron 2737 muestras en 60 s, un promedio de **45.6 Hz** porque al principio llegan a 4 Hz hasta que se piden. **Cumple ≥ 20 Hz.** **[M]**, alta.
- LOCAL_POSITION_NED: **0 Hz**, no llega (no hay GPS). **[M]**, alta.

| Altura | Muestras | sd [cm] | Pico a pico [cm] | Deriva [cm/min] | sd vz [cm/s] | Origen / confianza |
|---|---|---|---|---|---|---|
| `global` (barómetro, `relative_alt`) | 2737 | **11.9** | **70.5** | −26.8 | 0.28 | [M] alta |
| `vz` (integral de la vz del EKF) | 2737 | **2.0** | **4.4** | −6.3 | 0.28 | [M] alta |
| `local` | 0 | no llega | — | — | — | [M] alta |

- El barómetro repite lo del 3-nov: sd 12 cm y 65 cm pico a pico en aquel entonces.
- La integral de vz es unas 6 veces más estable en pico a pico.
- La sd de vz salió en 0.28 cm/s, contra 1.2 cm/s el 3-nov. Aquel valor era a 4 Hz con otro método. **[E]**, media en la comparación.

Salida completa: `salidas_prueba/C1_medir_altura.txt`.

### C2. `real/prueba_camara.py --mav udpin:127.0.0.1:14551 --segundos 30`: **NO TERMINÓ**

- **Qué pasó:** la Pi **se reinició sola** al arrancar la cámara (~16:33). `C2_prueba_camara_mav.txt` quedó vacío (0 bytes) y no se guardó ninguna imagen. Lo atribuyo al bajo voltaje (A2). **[E]**, media-alta: no hay journal persistente del arranque anterior que lo confirme.
- **Parámetros:** los leí aparte, con `PARAM_REQUEST_READ` y solo lectura (`salidas_prueba/C2_parametros.txt`). Todos son **[P]**, alta:

| Parámetro | Valor | Comentario |
|---|---|---|
| GUID_OPTIONS | 0 | `thrust` = tasa de ascenso; lo que pide `aterrizaje_real.py` (bit 3 en 0) |
| WP_SPD_UP / WP_SPD_DN | 2.5 / 1.5 m/s | |
| FS_GCS_ENABLE | 0 | Sin failsafe si se cae el enlace con la Pi; `aterrizaje_real.py` avisa con `--volar` |
| GUID_TIMEOUT | 3 s | |
| FLTMODE_CH / FLTMODE1..6 | 5 / **todos 0 (STABILIZE)** | **Con esto el radio no puede pasar a ALT_HOLD ni a GUIDED_NOGPS** (ver "requiere decisión") |
| LOG_BITMASK / LOG_DISARMED | 180222 / 2 | |
| MOT_THST_HOVER / MOT_HOVER_LEARN | 0.6875 / 2 | Todavía no aprendido en vuelo |
| BRD_SAFETY_DEFLT | 1 | Botón de seguridad activo; de ahí el aviso PreArm |

- **Inclinar el dron y ver la posición "nivelada": NO HECHO.** Necesita a alguien junto al dron y la cámara encendida.

### C2b. Repetición con la fuente nueva: `prueba_camara.py --mav udpin:127.0.0.1:14552 --segundos 20 --guardar 3`

**Condiciones:** 19:08 (hora laptop), uptime 169 s, por la 14552 (ya existe). Nadie movió el pad ni inclinó el dron. Las salidas están en `salidas_prueba/C2b_*.txt` y las imágenes en `imagenes/C2b/`.

**La Pi no se reinició**, pero **la fuente nueva tampoco alcanza con la cámara encendida**:
- **Voltaje:** EXT5V bajó a **4.63–4.90 V**. En reposo, antes y después, estaba en 4.80–4.94 V.
- **Bajo voltaje:** el kernel lo marcó de forma continua **20 s, de 176.8 a 197.1 s de uptime**, casi toda la prueba. `get_throttled` alternó entre `0x50000` y `0x50005`.
- **[M]**, alta.

| Dato | Valor | Origen / confianza |
|---|---|---|
| Cuadros procesados | 55.5 cuadros/s | [M] alta |
| Detecciones | **0 Hz**: no había pad en la imagen. La cámara ve una superficie cercana desenfocada. Ver `imagenes/C2b/`. | [M] alta |
| Detección + PnP (sin marcador) | mediana 11.5 ms, p95 23.1 ms | [M] alta |
| Latencia de la cámara (llegada − exposición) | mediana 8.7 ms, p95 14.0 ms | [M] alta |
| Telemetría por la 14552 | GLOBAL_POSITION_INT 50 Hz, ATTITUDE 50 Hz (≥ 20 Hz: OK) | [M] alta |
| Altura `global`, últimos 8 s, quieto | sd 9.5 cm, pico a pico 49.4 cm | [M] alta |
| Altura `vz`, últimos 8 s, quieto | sd 0.2 cm, pico a pico 0.5 cm | [M] alta |
| Exposición fija 4000 µs, ganancia 2, luz del cuarto (no la Flight Cage) | Brillo medio 90/255, p1–p99 de 53 a 150, 0 % saturado. No sale oscura con esta luz. | [M] media: escena sin pad |
| GUID_OPTIONS / WP_SPD_UP / WP_SPD_DN / FS_GCS_ENABLE / GUID_TIMEOUT | 0 / 2.5 / 1.5 / 0 / 3 | [P] alta |

**Sigue pendiente:** poner el pad debajo e inclinar el dron. Requiere a alguien junto al dron.

### C2c. Repetición con la tercera fuente: **PASA**

**Condiciones:** ~19:12 (hora laptop), uptime ~65 s, mismo comando que C2b. Salidas en `salidas_prueba/C2c_*.txt`, imágenes en `imagenes/C2c/`.

**Alimentación con la cámara encendida:**
- **Voltaje:** EXT5V entre **4.94 y 5.22 V**.
- **`get_throttled`:** `0x0` en las **30 de 30** lecturas.
- **Avisos de bajo voltaje en `dmesg` desde el arranque:** **0**.
- En reposo, antes de la prueba: 5.08–5.19 V.
- Sigue negociando 3000 mA: no es una fuente de 5 A con USB-PD.
- **[M]**, alta.

| Dato | Valor | Origen / confianza |
|---|---|---|
| Cuadros procesados | **59.4 cuadros/s** | [M] alta |
| Detección + PnP (sin marcador) | mediana 9.6 ms, p95 **11.2 ms** (con la fuente de C2b, el p95 fue de 23.1 ms) | [M] alta |
| Latencia de la cámara | mediana 7.5 ms, p95 8.2 ms | [M] alta |
| Telemetría por la 14552 | 42 Hz en la ventana de 2 s del final (≥ 20 Hz: OK). Está por debajo de 50 porque el servicio del grabador y este script piden tasas a la vez y MAVProxy las vuelve a bajar; no lo investigué más. | [M] alta en el dato; la causa es [E], baja |
| Detecciones | 0 Hz: no había pad en la imagen | [M] alta |
| Temperatura | 44.4 °C | [M] alta |

**Conclusión:** con esta fuente se pueden hacer las pruebas de banco con cámara (B, el resto de C2 y C3). Antes de volar con `--camara`, hay que repetir esta medición con la fuente que irá en el dron (el BEC o UBEC).

### B2b. Orientación de la cámara (`arriba_imagen`): **confirmada `adelante`**

**Condiciones:** 2026-11-06, de ~20:20 a 20:45 (hora de la Pi, que no es la real). Se usó `orientacion_vivo.py`, un stream con botones para probar cada valor. La Pi grabó los valores en vivo; están en `salidas_prueba/orientacion/`.

**Por qué B2 salió confuso:** en B2 se usó como "nariz" un lado del dron girado 90° respecto a la nariz real. La nariz real es **hacia donde apunta la flecha impresa en la Pixhawk** (`AHRS_ORIENTATION = 0` **[P]**, sin rotación de la placa). **[M]**, alta.

| Valor probado | Pad delante de la flecha | Pad a la derecha de la flecha | Resultado |
|---|---|---|---|
| `izquierda` (guardado a las 20:20) | adelante −25 cm* | derecha −22 cm* | al revés |
| `atras` (guardado a las 20:37) | adelante **−23 cm** | derecha **−20 cm** | al revés (180°) |
| **`adelante`** (guardado a las 20:44) | adelante **+17 a +20 cm** | derecha **+23 a +26 cm** | **correcto** |

\* Con `izquierda`, los movimientos se hicieron con la "nariz" girada 90°. Pasados a la nariz real, también salen al revés.

- **`config_dron.json` quedó con `arriba_imagen = "adelante"`**, el valor original. Solo cambió esa línea. Hay copias de cada valor intermedio (`config_dron.json.bak_*`). **[M]**, alta.
- **Pendiente:** C2 (compensación de la inclinación) se hizo con la orientación mal entendida y hay que repetirla. B3 tiene distancias cortas inconsistentes y también hay que repetirla.

### C3. `real/aterrizaje_real.py --freq 0`: **NO HECHA**

Necesita la cámara, que reinicia la Pi, y a alguien que mueva el pad. No hay salida de arranque ni log, y **`logs_real/` no existe**. Lo que sí se sabe, **[A]** de `config_dron.json` y del código:
- Fuente de altura `vz`.
- `--mav udpin:127.0.0.1:14552`, que hoy no existe. Para correrlo en la 14551 hay que agregar `--mav udpin:127.0.0.1:14551`.

---

## D. Grabador de vuelo (`~/grabador_vuelo/`)

**Dónde está:** el código, el servicio y el LEEME están en la Pi, en `~/grabador_vuelo/`, y en el zip, en `grabador_vuelo/`. El LEEME tiene la instalación, el uso, cómo descargar los datos, cómo saber que grabó sin computadora y el procedimiento de vuelo.

**Diseño:**

| Requisito | Cómo quedó |
|---|---|
| Conexión | `udpin:127.0.0.1:14553` por defecto (`--url`). Si MAVProxy no corre, usa el USB directo (`/dev/serial/by-id` del Pixhawk, sin el bootloader, o `/dev/ttyACM0`). Espera el HEARTBEAT del autopiloto. |
| Reconexión | Con 3 s sin mensajes anota `enlace_perdido`, cierra y vuelve a conectar. Anota `enlace_recuperado`, pide de nuevo las tasas y relee los parámetros. Nunca termina el programa. |
| No pelear el USB con MAVProxy | Solo abre el USB si MAVProxy lleva **10 s** sin correr: ni el proceso ni el servicio están `active`/`activating`. Así no lo abre durante un reinicio de MAVProxy. Si MAVProxy vuelve, suelta el USB en menos de 1 s. |
| Solo lectura | Solo `command_long_send(MAV_CMD_SET_MESSAGE_INTERVAL)` y `param_request_read_send`. No hay otro envío en el código. |
| Tasas | Las de la tabla pedida, repetidas cada 2 s. Si un mensaje de 50 Hz falta 200 ms, lo vuelve a pedir en ese momento, porque MAVProxy los regresa a 4 Hz cada ~15 s. |
| Parámetros | Los 21 pedidos van a `parametros.json`. `MOT_THST_HOVER` se relee 5 s después de cada desarme. |
| Tiempos | Cada fila lleva `n` (contador de la sesión), `t_mono`, `tb_ms` (`time_boot_ms`, o `time_usec`, o estimado), `tb_fuente`, `enlace` y `seq` MAVLink. No usa la fecha. |
| Archivos | `datos/sesion_NNN/`, con NNN creciente; nunca reutiliza una carpeta. Un CSV por tipo de mensaje con columnas fijas: los campos de pymavlink, con los arreglos separados en `q_0..q_3`. También `eventos.csv` y `sesion.json`. Graba desde el arranque, armado o no. |
| Robustez | `flush` + `os.fsync` cada 1 s. Con menos de 1 GB libre deja de grabar y lo anota. Cada mensaje va en try/except. SIGINT y SIGTERM cierran bien los archivos. |
| Servicio | `grabador_vuelo.service`, de usuario, `After=mavproxy.service` y `Restart=always`. **No instalado** (regla 3). |
| `--prueba N` | Imprime por mensaje el pedido, lo logrado y las filas, más la CPU. |
| `--camara` | Implementado en un **proceso aparte**, para no competir por el GIL con MAVLink. Cada 10 s revisa que los mensajes de 50 Hz sigan a 45 Hz o más y que `get_throttled` no marque bajo voltaje ni throttling; si no, apaga la cámara. **NO PROBADO:** la cámara reinicia la Pi con la alimentación actual. No usarlo en vuelo. |

### D1. `--prueba 60` con el Pixhawk conectado: **CUMPLE**

**Condiciones:** 16:47 (hora laptop), por la 14551 (no hay 14553), desarmado, radio apagado. Sesión de ejemplo: `sesion_006_D1/`, que en la Pi es `~/grabador_vuelo/datos/sesion_006`.

| Mensaje | Pedido [Hz] | Promedio de 60 s [Hz] | Estable, sin los 2 s iniciales, por `tb_ms` [Hz] | Filas | Origen / confianza |
|---|---|---|---|---|---|
| ATTITUDE | 50 | **48.1** | 48.9 | 2890 | [M] alta |
| ATTITUDE_TARGET | 50 | **49.2** | 50.0 | 2960 | [M] alta |
| GLOBAL_POSITION_INT | 50 | **48.3** | 49.2 | 2907 | [M] alta |
| NAV_CONTROLLER_OUTPUT | 50 | **48.4** | 49.2 (`tb_ms` estimado) | 2908 | [M] alta |
| RC_CHANNELS | 50 | **48.3** | 49.2 | 2907 | [M] alta |
| SCALED_IMU | 50 | **49.2** | 50.0 | 2961 | [M] alta |
| SERVO_OUTPUT_RAW | 50 | **48.3** | 49.2 (`tb_ms` estimado) | 2907 | [M] alta |
| VFR_HUD | 50 | **48.4** | 49.2 (`tb_ms` estimado) | 2908 | [M] alta |
| SCALED_PRESSURE | 20 | 18.3 | 18.6 | 1101 | [M] alta |
| LOCAL_POSITION_NED | 20 | 0, no llega sin GPS | — | 0 | [M] alta |
| VIBRATION / SYS_STATUS | 5 | 4.8 | — | 291 | [M] alta |

La tabla completa de `--prueba` está en `D1_prueba60_final.txt`. La primera corrida, con el código anterior, está en `D1_prueba60.txt` y también cumple (48.8–49.3 Hz).

**CPU:**
- `time.process_time` / tiempo real: **4.8 %** de un núcleo.
- `ps` a los 30 s: 5.4 %. RSS: 47 MB.
- En las ventanas de 10 s de `eventos.csv`: 4.6–5.0 %.
- **Cumple < 10 %.** **[M]**, alta.

**Disco:** ~3 MB por minuto (~180 MB por hora). Hay 48 GB libres. **[M]**, alta.

**`tb_ms` estimado:** NAV_CONTROLLER_OUTPUT y VFR_HUD no traen tiempo del Pixhawk, y el `time_usec` de SERVO_OUTPUT_RAW es de 32 bits y da la vuelta cada 71 min. Por eso su `tb_ms` se estima con la relación de relojes (`tb_fuente = est`). La primera fila de la sesión puede quedar sin `tb_ms`, porque todavía no hay relación de relojes.

**Huecos:** en ATTITUDE, RC_CHANNELS y GLOBAL_POSITION_INT hubo 6–7 huecos de 150–260 ms en 60 s. Coinciden con los momentos en que MAVProxy vuelve a pedir sus streams a 4 Hz, cada ~15 s. ATTITUDE_TARGET y SCALED_IMU no tienen huecos. **[M]**, alta en el dato; la causa es **[E]**, media.

**Retraso de MAVProxy:** `t_mono − tb_ms`, relativo al mínimo, tiene mediana 3 ms, **p95 ~60 ms y máximo ~195 ms**. MAVProxy reenvía en ráfagas. **[M]**, alta.

> **Para Alberto:** para τ y el retraso de actitud, usa `tb_ms`. El mismo retraso irregular lo tiene `aterrizaje_real.py` si lee por MAVProxy.

**Después de D1:** solo cambió un comentario del código. La versión que está en la Pi y en el zip es esa.

### D2. Desconectar y reconectar el USB: **SIMULADA**, no se desconectó el USB

- **Por qué simulada:** no había nadie junto al dron.
- **Intento 1:** `systemctl --user restart mavproxy`. Sin cambiar la configuración, el corte fue de < 0.5 s, menor que el umbral de 3 s, así que no hubo pérdida que registrar. Correcto, pero no prueba nada.
- **Intento 2:** congelé MAVProxy 8 s (`systemctl --user kill -s SIGSTOP`, luego `SIGCONT`). Resultado en `eventos.csv` (sesión 005):
  ```
  523.84  enlace_perdido      3 s sin mensajes (udp)
  528.84  enlace_recuperado   udpin:127.0.0.1:14551 (udp), sistema 1 comp 1, enlace 2
  529.12  parametros          reconexion: 21 leidos
  ```
  - El hueco en ATTITUDE es de 8.12 s; las filas nuevas tienen `enlace = 2`.
  - El programa siguió hasta el SIGTERM y cerró con exit 0.
  - **[M]**, alta para el camino UDP.
- **Lo que falta probar:**
  - **USB real:** la Pixhawk desaparece de `/dev` y MAVProxy se reinicia. Por diseño debería verse igual que el intento 2, pero no está probado.
  - **El camino de USB directo:** pide detener MAVProxy más de 10 s. No lo hice, para no tocar el servicio.

Salida completa: `salidas_prueba/D2_reconexion_simulada.txt`.

### D3. Matar el proceso a mitad de la sesión: **CUMPLE** con `kill -9`; el corte de energía NO se hizo

- Grabador en segundo plano y `kill -9` a los ~25 s (sesión 003).
- **Los 28 CSV quedan legibles, ninguno con la última fila cortada.**
- La última fila de los mensajes de 50 Hz está **0.72–0.74 s antes del kill**, que es lo esperado con `fsync` cada 1 s. **[M]**, alta.
- Sin la fila `fin` en `eventos.csv`, se reconoce que la sesión se cortó.
- **Corte de energía:** no se hizo a propósito; requiere a alguien. **Pero sí ocurrió uno real** en C2 (la Pi se apagó sola). No había grabador corriendo en ese momento.

Salida completa: `salidas_prueba/D3_kill9.txt`.

### D4. Mover el radio desarmado: **NO HECHA**

`RC_CHANNELS` llega a 50 Hz con **`chancount = 0`, `rssi = 255` y chan1..8 = 0** en toda la sesión 006. **[M]**, alta. El receptor no tiene señal: radio apagado o receptor sin conectar o sin enlazar. Hace falta encender el radio y mover los sticks.

### D5. Reinicio sin computadora: **CUMPLE**

Carlos cambió la fuente de la Pi, así que hubo un corte de energía real con la laptop sin sesión abierta.
- **Al volver:** el servicio arrancó solo y creó **`sesion_009`** (boot_id `3af52be1…`).
- **Conexión:** se conectó por `udpin:127.0.0.1:14553` 0.4 s después de iniciar.
- **Tasas:** en la primera ventana de 10 s, ATTITUDE a 48.8 Hz y ATTITUDE_TARGET a 50.0 Hz, con 3.9 % de CPU.
- **[M]**, alta.

**Fuente nueva** (2026-11-06, ~19:07 hora laptop; uptime 50–108 s):
- **EXT5V:** 4.85–4.95 V, contra 4.78–4.89 V con la anterior. **[M]**, alta.
- **Corriente negociada:** sigue en **3000 mA**; no negocia 5 A por PD. **[M]**, alta.
- **Bajo voltaje:** 3 avisos en los primeros 39 s del arranque y ninguno en los 70 s siguientes. Con la fuente anterior había uno cada 20–60 s. **[M]**, alta.
- **Pendiente:** no la he probado con la cámara encendida.

**Sesiones creadas en la Pi:** `~/grabador_vuelo/datos/sesion_001` a `sesion_006` (pruebas de hoy), `sesion_007` (prueba de 15 s por la 14553 nueva: 47.0 Hz y 5.5 % de CPU) y `sesion_008` (la primera del servicio, que sigue grabando).

## Cambios hechos con el OK de Carlos (2026-11-06, 16:53–16:55, hora laptop)

| Cambio | Detalle | Cómo deshacerlo |
|---|---|---|
| Salidas 14552 y 14553 en MAVProxy | En la línea `exec` de `~/mav/mavproxy_start.sh` se agregó `--out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14553`, y luego `systemctl --user restart mavproxy`. MAVProxy está `active`, con las 5 salidas. El respaldo es `~/mav/mavproxy_start.sh.bak_antes_14552_14553`; el `.bak` anterior no se tocó. | `cp ~/mav/mavproxy_start.sh.bak_antes_14552_14553 ~/mav/mavproxy_start.sh` y luego `systemctl --user restart mavproxy` |
| Servicio `grabador_vuelo` | Copiado a `~/.config/systemd/user/`, más `daemon-reload` y `enable --now`. Queda `active` y `enabled`; linger = yes. | `systemctl --user disable --now grabador_vuelo` |

Lo que implica:
- Con el servicio activo, **la 14553 queda ocupada**. Para usar el grabador a mano hay que detener el servicio primero.
- La 14552 queda libre para `aterrizaje_real.py`, `prueba_camara.py` y `medir_altura.py`, que ya la usan por defecto en `config_dron.json`.
- La 14551 sigue siendo de `fc.py` y `precland.py`.

---

## Requiere decisión

| # | Cambio | Tipo | Por qué |
|---|---|---|---|
| 1 | **Revisar la alimentación de la Pi.** La fuente nueva mejora en reposo, pero con la cámara baja a 4.63 V y marca bajo voltaje continuo (C2b). Sigue negociando 3 A. **La tercera fuente (C2c) ya pasa con la cámara.** Para el dron falta confirmarlo con el BEC antes de cualquier prueba con cámara o vuelo: fuente de 5 V / 5 A con USB-PD, o BEC de 5 V con 5 A o más, con cable corto y grueso. Y anotar con qué se alimenta. | hardware | Bajo voltaje cada 20–60 s; la Pi se reinició sola al encender la cámara (A2, C2). |
| 2 | **HECHO con el OK de Carlos.** Agregar `--out=udp:127.0.0.1:14553` (grabador) y `--out=udp:127.0.0.1:14552` (scripts de Alberto) en `~/mav/mavproxy_start.sh`, en la línea de `exec`, después de `--out=udp:127.0.0.1:14551`. Luego `systemctl --user restart mavproxy`. La línea completa está en `grabador_vuelo/LEEME.md`. | servicio de la Pi | Sin la 14553 el servicio del grabador no recibe nada. Sin la 14552, `aterrizaje_real.py`, `prueba_camara.py` y `medir_altura.py` necesitan `--mav` a la 14551 y no pueden convivir con `fc.py`/`precland.py`. |
| 3 | **HECHO con el OK de Carlos;** D5 cumple. Instalar `grabador_vuelo.service` (`cp` a `~/.config/systemd/user/`, `daemon-reload` y `enable --now`) y luego hacer D5. | servicio de la Pi | Para que grabe al encender, sin computadora. |
| 4 | **`LOG_BITMASK` 180222 → 180223** (agrega ATTITUDE_FAST). | parámetro del Pixhawk | El Pixhawk también guardaría la actitud a alta velocidad en su .bin, como respaldo del grabador. |
| 5 | **Asignar ALT_HOLD (modo 2)** a una posición de `FLTMODE1..6` (canal 5). Más adelante, también **GUIDED_NOGPS (modo 20)** para `aterrizaje_real.py --volar`. | parámetro del Pixhawk | Hoy los seis son STABILIZE: el procedimiento de vuelo (paso 2, pasar a ALT_HOLD) **no se puede hacer** desde el radio. |
| 6 | `FS_GCS_ENABLE` (hoy 0): decidir antes de volar con `--volar`. No hace falta para el vuelo manual del grabador. | parámetro del Pixhawk | Sin failsafe si se cae el enlace con la Pi. |
| 7 | Opcional: `usb_max_current_enable=1` en `/boot/firmware/config.txt`. **Solo** si la fuente realmente da 5 A. | configuración de la Pi | Con una fuente de 3 A los USB quedan limitados a 600 mA en total, y de ahí se alimenta el Pixhawk en el banco. |

## Pendientes (requieren a alguien junto al dron o resolver el punto 1)

| Prueba | Qué falta |
|---|---|
| B1–B5 | Todo: medir el pad, orientación, distancias, rendimiento y exposición. Después del punto 1. |
| C2 | Correr `prueba_camara.py --mav …` completo e inclinar el dron. |
| C3 | Correr `aterrizaje_real.py --freq 0 --mav udpin:127.0.0.1:14551` (o la 14552), mover el pad 30 s y guardar `logs_real/`. |
| D2 | Desconectar el USB de verdad. |
| D3 | Cortar la energía de verdad. |
| D4 | Encender el radio y mover los sticks: `RC_CHANNELS` debe cambiar y `chancount` debe ser > 0. |
| D5 | ~~Hecho (sesión 009).~~ Reiniciar la Pi sin laptop y comprobar que hay una sesión nueva con `tasas` ≈ 50 Hz. |
| `--camara` | Probarlo en banco después del punto 1 (tasas ≥ 45 Hz y `get_throttled` limpio). |

## Contenido del zip `f450_para_alberto_2.zip`

| Archivo | Contenido |
|---|---|
| `REPORTE_F450_2.md` | Este reporte |
| `salidas_prueba/` | A1, A2, C1, C2 (vacío y parámetros), D1 (dos corridas), D2 y D3 |
| `imagenes/C2b/`, `imagenes/C2c/` | 3 cuadros de cada prueba (sin pad; exposición 4000 µs, ganancia 2) |
| `logs_real/` | **Vacía:** C3 no se corrió |
| `grabador_vuelo/` | `grabador_vuelo.py`, `grabador_vuelo.service` y `LEEME.md` |
| `sesion_006_D1/` | Sesión de ejemplo de D1: 26 CSV de mensajes, `eventos.csv`, `parametros.json` y `sesion.json` |
