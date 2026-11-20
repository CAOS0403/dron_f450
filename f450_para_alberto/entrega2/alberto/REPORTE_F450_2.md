# F450 real (2): preparación y grabador de vuelo

**Fecha:** 2026-11-06 (hora de la laptop, CST). **Preparado por:** Carlos Ortiz.

**Alcance de esta entrega:** secciones **A** (preparación) y **D** (grabador de vuelo). **Las pruebas de banco B y C no se incluyen.** Se hicieron en parte, pero los resultados no son confiables: la primera alimentación de la Pi era insuficiente y la "nariz" usada en las pruebas estaba girada 90° respecto a la real. Se repetirán y se mandarán aparte.

Una cosa sí quedó confirmada y afecta la configuración de Alberto: **`arriba_imagen = "atras"` en `real/config_dron.json`** (guardado el 2026-11-09 a las 21:05, hora de la Pi). La nariz es hacia donde apunta la flecha impresa en la Pixhawk (`AHRS_ORIENTATION = 0` [P]). Carlos lo comprobó junto al dron: la flecha NARIZ del video coincide con la flecha de la Pixhawk, y al mover el pad los números crecen y bajan en la dirección correcta. **[M]**, Carlos; confianza media-alta.

> **Ojo:** el 2026-11-06, la misma prueba salió bien con `"adelante"`, el valor original (pad delante de la flecha: adelante +17 a +20 cm; a su derecha: derecha +23 a +26 cm). Un cambio de 180° entre esas fechas indica que **se movió físicamente la cámara o la Pixhawk** **[E]**. Antes de volar con `--volar` hay que repetir la prueba B2 (posiciones quietas con el pad) con el montaje definitivo, y no volver a mover la cámara ni la Pixhawk después.

**Cumplimiento de las reglas:**
- No se cambió ningún parámetro del Pixhawk.
- No se armó nada, no se cambió de modo y no había hélices.
- Con el OK de Carlos se agregaron las salidas 14552 y 14553 a MAVProxy y se instaló el servicio del grabador (sección "Cambios hechos con el OK de Carlos").
- No se borró ni se sobrescribió ningún log.

**Reloj:** la Pi no tiene NTP; marcaba 22-oct mientras en la laptop era 6-nov. Las salidas traen las dos horas.

**Etiquetas de origen:**
- **[P]** leído del Pixhawk.
- **[A]** de un archivo.
- **[M]** medido.
- **[E]** estimado o inferido.

**Confianza:** alta, media o baja.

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
- **Con qué se alimentaba:** una fuente; el modelo no se anotó.

Salida completa: `salidas_prueba/A2_throttled.txt`.

**Se cambió la fuente dos veces** (hora laptop: ~19:05 y ~19:10):

| Fuente | En reposo | Con la cámara encendida | Origen / confianza |
|---|---|---|---|
| 1.ª (la de arriba) | 4.78–4.89 V, bajo voltaje cada 20–60 s | **la Pi se reinició** | [M] alta |
| 2.ª | 4.85–4.95 V, sin avisos | 4.63–4.90 V, bajo voltaje continuo 20 s | [M] alta |
| **3.ª (la actual)** | **5.08–5.19 V**, `0x0` | **4.94–5.22 V, `0x0` en 30/30 lecturas, 0 avisos** | [M] alta |

La 3.ª fuente también negocia solo 3000 mA (no es USB-PD de 5 A), pero aguanta la cámara y el grabador. En el banco siguiente, de ~25 min con cámara, `get_throttled` siguió en `0x0` y EXT5V en 5.10–5.22 V. **Antes de volar hay que repetir esta medición con el BEC o UBEC que irá en el dron.**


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
- **Corte de energía:** no se hizo a propósito; requiere a alguien. **Pero sí ocurrió uno real** con la 1.ª fuente, al encender la cámara (la Pi se apagó sola). No había grabador corriendo en ese momento.

Salida completa: `salidas_prueba/D3_kill9.txt`.

### D4. Mover el radio desarmado: **NO HECHA**

`RC_CHANNELS` llega a 50 Hz con **`chancount = 0`, `rssi = 255` y chan1..8 = 0** en toda la sesión 006. **[M]**, alta. El receptor no tiene señal: radio apagado o receptor sin conectar o sin enlazar. Hace falta encender el radio y mover los sticks.

### D5. Reinicio sin computadora: **CUMPLE**

Carlos cambió la fuente de la Pi, así que hubo un corte de energía real con la laptop sin sesión abierta.
- **Al volver:** el servicio arrancó solo y creó **`sesion_009`** (boot_id `3af52be1…`).
- **Conexión:** se conectó por `udpin:127.0.0.1:14553` 0.4 s después de iniciar.
- **Tasas:** en la primera ventana de 10 s, ATTITUDE a 48.8 Hz y ATTITUDE_TARGET a 50.0 Hz, con 3.9 % de CPU.
- **[M]**, alta.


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

## Para la simulación (Gazebo + SITL)

Lo que sale de esta entrega y sirve para ajustar el modelo:

| Dato | Valor | Origen / confianza |
|---|---|---|
| Orientación de la cámara | `arriba_imagen = "atras"` con el montaje actual (nariz = flecha de la Pixhawk); el 6-nov era `"adelante"` (ver arriba) | [M] media-alta |
| Tasa de telemetría que llega a la Pi por MAVProxy | 48–50 Hz en ATTITUDE, GLOBAL_POSITION_INT, RC_CHANNELS, SERVO_OUTPUT_RAW, VFR_HUD y NAV_CONTROLLER_OUTPUT; 50.0 Hz en ATTITUDE_TARGET y SCALED_IMU | [M] alta (D1) |
| Huecos en la telemetría | 150–260 ms, cada ~15 s, cuando MAVProxy vuelve a pedir sus streams a 4 Hz (el grabador y `aterrizaje_real.py` los vuelven a pedir) | [M] alta en el dato, [E] media en la causa |
| Retraso de MAVProxy (llegada a la Pi − `time_boot_ms`) | mediana 3 ms, **p95 ~60 ms, máximo ~195 ms**; llega en ráfagas | [M] alta (D1) |
| LOCAL_POSITION_NED | **no llega** sin GPS; la altura sale de GLOBAL_POSITION_INT (barómetro) o de la integral de `vz` | [M] alta |
| Parámetros de actitud y altura | en `sesion_006_D1/parametros.json`: ATC_INPUT_TC 0.1, ATC_ANG_RLL/PIT_P 4.5, ATC_RAT_RLL/PIT P/I/D 0.135/0.135/0.0036, PSC_D_VEL_P 5, PSC_D_ACC_P/I 0.05/0.1, WP_SPD_UP/DN 2.5/1.5 m/s, GUID_OPTIONS 0, EK3_SRC1_POSZ 1, EK3_SRC1_VELZ 3, EK3_ALT_M_NSE 2 | [P] alta |
| MOT_THST_HOVER | 0.6875, **todavía no aprendido** (MOT_HOVER_LEARN = 2, sin vuelo) | [P] alta en el valor, baja como dato físico |

**Lo que todavía falta para la simulación**, y para lo que sirve el grabador: τ y retraso de roll y pitch, respuesta de la velocidad vertical, ruido de la altura con los motores girando y acelerador de hover. Sale del vuelo manual con el procedimiento de `grabador_vuelo/LEEME.md`, después de asignar ALT_HOLD al radio (requiere decisión 3).

---

## Requiere decisión

| # | Cambio | Tipo | Por qué |
|---|---|---|---|
| 1 | **Alimentación en el dron:** BEC/UBEC de 5.1–5.3 V con 5 A continuos o más, cable corto y grueso. Medir `get_throttled` y EXT5V con la cámara encendida antes de volar. | hardware | La 1.ª fuente reiniciaba la Pi con la cámara; la 3.ª funciona, pero es de banco (A2). |
| 2 | **`LOG_BITMASK` 180222 → 180223** (agrega ATTITUDE_FAST). | parámetro del Pixhawk | El Pixhawk también guardaría la actitud a alta velocidad en su .bin, como respaldo del grabador. |
| 3 | **Asignar ALT_HOLD (modo 2)** a una posición de `FLTMODE1..6` (canal 5). Más adelante, también **GUIDED_NOGPS (modo 20)** para `aterrizaje_real.py --volar`. | parámetro del Pixhawk | Hoy los seis son STABILIZE: el paso 2 del procedimiento de vuelo (pasar a ALT_HOLD) **no se puede hacer** desde el radio. |
| 4 | `FS_GCS_ENABLE` (hoy 0): decidir antes de volar con `--volar`. No hace falta para el vuelo manual del grabador. | parámetro del Pixhawk | Sin failsafe si se cae el enlace con la Pi. |
| 5 | Opcional: `usb_max_current_enable=1` en `/boot/firmware/config.txt`. **Solo** si la fuente realmente da 5 A. | configuración de la Pi | Con 3 A negociados, los USB quedan limitados a 600 mA en total. |
| — | ~~Salidas 14552/14553 en MAVProxy~~ y ~~servicio del grabador~~ | servicio de la Pi | **Hechos** con el OK de Carlos (ver arriba). |

## Pendientes

| Prueba | Qué falta |
|---|---|
| D2 | Desconectar el USB de verdad (solo se simuló). |
| D3 | Cortar la energía a propósito a mitad de una sesión (solo se probó `kill -9`). |
| D4 | Encender el radio y mover los sticks: `RC_CHANNELS` debe cambiar y `chancount` debe ser > 0. |
| `--camara` | Probarlo en banco con la fuente actual (tasas ≥ 45 Hz y `get_throttled` limpio). |
| B y C | Se repiten y se mandan aparte, ya con la nariz correcta (flecha de la Pixhawk). |

## Contenido del zip `f450_para_alberto_2.zip`

| Archivo | Contenido |
|---|---|
| `REPORTE_F450_2.md` | Este reporte |
| `salidas_prueba/` | A1, A2, D1 (dos corridas), D2, D3, D5 y el `mavproxy_start.sh` nuevo |
| `grabador_vuelo/` | `grabador_vuelo.py`, `grabador_vuelo.service` y `LEEME.md` |
| `sesion_006_D1/` | Sesión de ejemplo de D1: 26 CSV de mensajes, `eventos.csv`, `parametros.json` y `sesion.json` |
