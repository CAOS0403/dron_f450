# Grabador de vuelo del F450

Graba por MAVLink, a 50 Hz, la actitud, la actitud pedida, la altura, el radio y los motores mientras el equipo vuela el F450 a mano con el radio (ALT_HOLD o STABILIZE). No hace falta una computadora conectada.

El log del Pixhawk guarda la actitud a solo 10 Hz (`LOG_BITMASK = 180222`, sin ATTITUDE_FAST), y eso no alcanza para medir la constante de tiempo de roll y pitch. Por eso se graba desde la Pi.

**Es de solo lectura.** Lo único que envía al Pixhawk es `MAV_CMD_SET_MESSAGE_INTERVAL` (pide las tasas cada 2 s) y `PARAM_REQUEST_READ`. Nunca arma, nunca cambia de modo, nunca escribe parámetros y nunca manda comandos de movimiento.

## Archivos

| Archivo | Qué es |
|---|---|
| `grabador_vuelo.py` | El programa (Python 3 + pymavlink, ya instalados en la Pi) |
| `grabador_vuelo.service` | Servicio systemd de usuario para que arranque al encender la Pi |
| `datos/sesion_NNN/` | Una carpeta por arranque; NNN crece y nunca se sobrescribe |

Lo que hay en cada sesión:

| Archivo | Contenido |
|---|---|
| `sesion.json` | `boot_id`, `uptime`, argumentos y `get_throttled` al arrancar. La hora de la Pi **no es real** (no tiene NTP). |
| `parametros.json` | Cada lectura de parámetros: una al conectar y otra de `MOT_THST_HOVER` 5 s después de cada desarme |
| `eventos.csv` | Inicio, conexión, armado, desarmado, cambios de modo, STATUSTEXT, pérdida y recuperación del enlace, tasas y CPU cada 10 s, disco lleno y fin |
| `<MENSAJE>.csv` | Un CSV por tipo de mensaje del autopiloto, por ejemplo `ATTITUDE.csv` o `RC_CHANNELS.csv` |
| `camara.csv` | Solo con `--camara` (ver abajo) |

Columnas comunes de cada `<MENSAJE>.csv`, seguidas de todos los campos del mensaje con los nombres de pymavlink. Los arreglos se separan; por ejemplo, `ATTITUDE_TARGET.q` queda como `q_0..q_3`.

| Columna | Qué es |
|---|---|
| `n` | Contador de filas de la sesión. Todas las tablas comparten el mismo contador, así que sirve para ordenar todo. |
| `t_mono` | `time.monotonic()` de la Pi al recibir el mensaje [s] |
| `tb_ms` | Tiempo del Pixhawk [ms desde su arranque]. Es el `time_boot_ms` del mensaje, o `time_usec/1000`, o un valor estimado con la relación de relojes; `tb_fuente` dice cuál. |
| `tb_fuente` | `msg`, `usec` o `est` |
| `enlace` | Número de conexión; sube en cada reconexión |
| `seq` | Secuencia MAVLink, para contar paquetes perdidos |

Para calcular τ y el retraso, usa `tb_ms` (el reloj del Pixhawk). `t_mono` incluye el retraso de MAVProxy, que es irregular: mediana 3 ms, p95 ~60 ms y máximo ~195 ms medidos en banco.

Mensajes y tasas que pide:
- **50 Hz:** ATTITUDE, ATTITUDE_TARGET, GLOBAL_POSITION_INT, VFR_HUD, RC_CHANNELS, SERVO_OUTPUT_RAW, NAV_CONTROLLER_OUTPUT y SCALED_IMU.
- **20 Hz:** SCALED_PRESSURE y LOCAL_POSITION_NED (sin GPS no llega).
- **5 Hz:** VIBRATION y SYS_STATUS.

También graba todo lo demás que mande el autopiloto (HEARTBEAT, STATUSTEXT y los streams de 4 Hz de MAVProxy). Si un mensaje de 50 Hz deja de llegar 200 ms, porque MAVProxy o una estación de tierra regresaron los streams a 4 Hz, lo vuelve a pedir en ese momento.

Gasta unos 3 MB por minuto (unos 180 MB por hora). Si quedan menos de 1 GB libres, deja de grabar y lo anota en `eventos.csv`.

## Instalación

Ya está copiado en la Pi, en `~/grabador_vuelo/`. Para copiarlo otra vez desde la laptop:

```bash
scp -r grabador_vuelo pi:~/
```

### Lo que falta para que arranque solo (requiere el OK de Carlos)

**1. Salida extra en MAVProxy.** El grabador escucha en `udpin:127.0.0.1:14553`. En `~/mav/mavproxy_start.sh` hay que agregar `--out=udp:127.0.0.1:14553` a la línea de `exec`. Queda así:

```
    exec "$HOME/.local/bin/mavproxy.py" --master="$DEV" --baudrate 115200 \
      --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14553 --out=udp:192.168.137.1:14550 --out=udpbcast:10.42.0.255:14550 \
      --daemon --non-interactive --state-basedir="$HOME/mav/logs"
```

Después, reinicia MAVProxy:

```bash
systemctl --user restart mavproxy
```

Conviene agregar también `--out=udp:127.0.0.1:14552`, que es la que usan `aterrizaje_real.py`, `prueba_camara.py` y `medir_altura.py` de Alberto. La 14551 sigue siendo de `fc.py` y `precland.py`.

**2. Instalar el servicio.** La Pi ya tiene linger activado para el usuario `drones` (igual que MAVProxy).

```bash
cp ~/grabador_vuelo/grabador_vuelo.service ~/.config/systemd/user/
```

```bash
systemctl --user daemon-reload
```

```bash
systemctl --user enable --now grabador_vuelo
```

Para revisarlo:

```bash
systemctl --user status grabador_vuelo
```

```bash
journalctl --user -u grabador_vuelo -n 30
```

Para quitarlo:

```bash
systemctl --user disable --now grabador_vuelo
```

**Sin el paso 1:** el servicio arranca, pero no recibe nada en la 14553 y anota `esperando` en `eventos.csv` (se crea una sesión vacía). Solo usa el USB directo si MAVProxy lleva 10 s sin correr, para no abrir el puerto mientras MAVProxy se reinicia.

## Uso a mano

```bash
cd ~/grabador_vuelo
```

```bash
python3 grabador_vuelo.py --prueba 30
```

Graba 30 s e imprime, por cada mensaje, la tasa lograda, las filas y la CPU usada.

```bash
python3 grabador_vuelo.py
```

Graba hasta Ctrl+C. Ctrl+C y SIGTERM cierran bien los archivos.

```bash
python3 grabador_vuelo.py --url udpin:127.0.0.1:14551 --prueba 60
```

Usa la 14551 mientras no exista la 14553. Solo se puede si `fc.py` y `precland.py` **no** están corriendo, porque solo un proceso puede escuchar en ese puerto.

**No corras dos grabadores a la vez en el mismo puerto.** Si el servicio está activo, detenlo antes de usarlo a mano:

```bash
systemctl --user stop grabador_vuelo
```

Opciones: `--url`, `--serial` (USB directo; `auto` busca el Pixhawk en `/dev/serial/by-id` o `/dev/ttyACM0`), `--solo-udp`, `--datos`, `--min-libre-gb`, `--prueba S`, `--camara` y `--paquete` (carpeta de `dron_f450_sim`, para `--camara`).

### `--camara` (opcional, apagada por defecto)

Graba también la detección del pad con el paquete `dron_f450_sim` (`real/entradas_pi.py`, `scripts/vision_pad.py` y `real/config_dron.json`).

Por cada cuadro escribe en `camara.csv`:
- la hora del sensor en el reloj monotónico de la Pi (`t_sensor_mono`);
- el ID;
- la posición del pad en el marco de la cámara (`x_cam`, `y_cam`, `z_cam` [m], marco OpenCV);
- el lado en px.

La cámara corre en un proceso aparte para no frenar la lectura de MAVLink. Cada 10 s el grabador revisa dos cosas y apaga la cámara si alguna falla:
- que los mensajes de 50 Hz sigan llegando a 45 Hz o más;
- que `vcgencmd get_throttled` no marque bajo voltaje ni throttling.

**No está probado en la Pi:** con la fuente actual, la Pi se reinició sola al encender la cámara (ver REPORTE_F450_2.md). No usar `--camara` en vuelo hasta resolver la alimentación.

## Cómo saber que grabó, sin computadora

1. **Antes de volar:** con el servicio instalado, espera ~1 min después de encender la Pi. Si hay una laptop o un celular en la red Wi-Fi `dron-pi`, revisa que la última sesión crezca:

   ```bash
   ssh pi-wifi 'ls -d ~/grabador_vuelo/datos/sesion_* | tail -1; tail -2 $(ls -d ~/grabador_vuelo/datos/sesion_* | tail -1)/eventos.csv'
   ```

   Cada 10 s debe aparecer una línea `tasas` con ATTITUDE≈50.
2. **Después del vuelo:** que exista una sesión nueva y que su `eventos.csv` tenga `armado` y `desarmado`.
3. Cada sesión empieza con `inicio` y termina con `fin`. Si no hay `fin`, se cortó la energía; los CSV siguen siendo legibles hasta ~1 s antes del corte.

## Descargar los datos a la laptop

Por cable (`ssh pi`) o por la red Wi-Fi `dron-pi` (`ssh pi-wifi`):

```bash
scp -r pi:~/grabador_vuelo/datos/sesion_012 .
```

Para traer todas las sesiones:

```bash
rsync -av pi:~/grabador_vuelo/datos/ ./datos_grabador/
```

Anota junto a cada sesión la hora real, el número de log del Pixhawk y qué se hizo. La Pi no tiene reloj real.

## Procedimiento de vuelo (lo hace el piloto; el grabador corre solo)

1. Encender la Pi y esperar ~1 min a que arranquen MAVProxy y el grabador.
2. Armar en STABILIZE, despegar y pasar a ALT_HOLD a ~1 m sobre el pad quieto.
3. 10 s quieto.
4. 4 escalones de roll: mover el stick rápido a ~1/3 del recorrido, sostener 1–2 s y regresar al centro. Alternar derecha e izquierda, con 3 s entre escalones.
5. 4 escalones de pitch, igual.
6. 3 escalones verticales: subir ~1 s y regresar al centro, bajar ~1 s y regresar al centro, con 3 s entre cada uno.
7. 10 s quieto. Aterrizar y desarmar.
8. Anotar a mano la hora, el número de sesión del grabador y el número de log del Pixhawk.

Notas para el equipo:
- Hoy `FLTMODE1..6` son todos STABILIZE: el radio **no puede** pasar a ALT_HOLD. Hay que asignarlo antes del vuelo; es un cambio de parámetro (ver REPORTE_F450_2.md).
- Con el radio apagado, `RC_CHANNELS` llega con `chancount = 0` y todos los canales en 0. Antes de volar, revisa que los canales se muevan.
