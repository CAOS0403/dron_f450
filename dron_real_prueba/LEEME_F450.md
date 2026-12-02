# Control de la simulación en el F450 (otro control, aparte de `aterrizar.py`)

Este paquete (`dron_real_prueba.zip`, 19 nov 2026) es **otro controlador** de aterrizaje: es el
`aterrizaje_pd_ff.py` probado en Gazebo + SITL. No reemplaza a `codigo_pi/aterrizar.py`. En el Pi
vive en `~/dron_real` y el nuestro sigue en `~/mav`. Los dos usan la cámara y el puerto 14551, así
que **nunca corren a la vez**: `dron_real.sh` detiene el otro antes de arrancar.

El README del paquete explica el control. Este archivo explica solo lo que se agregó para el F450.

## Lo agregado (ningún archivo original se modificó; los sha256 de `pi/VERSION.txt` siguen valiendo)

| Archivo | Qué hace |
|---|---|
| `instalar_en_pi.sh` | Instala desde la laptop. Copia `pi/` a `~/dron_real`, baja **en la laptop** las ruedas aarch64 fijadas (el Pi no necesita internet), crea el venv y corre las verificaciones |
| `pi/dron_real.sh` | Atajo en el Pi: `seco`, `seco-anillo`, `volar`, `volar-anillo`, `camara`, `ver`, `stop`, `estado`. Corre en tmux `dron_real`. Para `aterrizar.py`/`hover_1m.py` y el video `stream_vuelo`, y lo vuelve a encender al terminar |
| `pi/real/aterrizaje_f450.py` | Lanzador: `aterrizaje_real.py` con `config_f450.json`, más `--anillo` |
| `pi/real/config_f450.json` | `config_dron.json` con el centro del ID 2 **medido** (−14.75, +15.73 mm, del `pad_layout_20261119.json`) y la ruta del layout del anillo |
| `pi/real/detector_anillo.py` | Detector opcional con los IDs 1, 2 y el anillo 10–17. Calcula una sola pose con todos los marcadores visibles. Sin anillo a la vista devuelve exactamente lo mismo que el detector original |
| `pi/real/autoprueba_anillo.py` | Imágenes sintéticas del pad actual con la calibración real |
| `pi/real/pad_layout_20261119.json` | Copia de `codigo_pi/pad_layout_20261119.json` |
| `pi/real/video_f450.py`, `pi/real/prueba_camara_f450.py` | (20 nov, hechos en el Pi y traídos al repo el 23 nov) Video MJPEG en `:8000` mientras corre el control (`--sin-video` lo apaga) y prueba de cámara con `--anillo` |
| `pi/real/registro_seguro.py` | (23 nov) Logs que sobreviven a un corte de luz de la Pi: flush cada 0.5 s y `fsync` en otro hilo cada 1 s del CSV del intento, `resumen.csv` y la consola. Se pierde ~1 s, no el intento. No cambia el control; en el Pi la escritura sigue en ~40 µs por ciclo |
| `traer_y_analizar.sh` | Trae `logs_real/` y las últimas sesiones del grabador, y corre `pc/analizar_vuelo.sh` con `--condicion z --freq-plataforma 0.126` |

Sin `--anillo`, el detector es el de la simulación: el control vuela tal como se probó. Con `--anillo` se usa
además el pad actual completo.

## Pasos

```bash
bash ~/dron_f450/dron_real_prueba/instalar_en_pi.sh pi        # o pi-wifi
```
```bash
ssh pi '~/dron_real/dron_real.sh camara 30'                   # detección >= 25 Hz, latencia, enlace (14552)
```
```bash
ssh pi '~/dron_real/dron_real.sh seco-anillo --etiqueta "seco osc 0.126"'
```
En seco, el piloto vuela en ALT_HOLD sobre el pad oscilando ≥ 20 s y revisa con `dron_real.sh ver` que diga
`CENTRADO` y que mida un periodo de ~7.9 s. Luego:
```bash
ssh pi '~/dron_real/dron_real.sh volar-anillo --etiqueta "osc 0.126"'
```
Se activa igual que nuestro control: **CH5 a la derecha = GUIDED_NOGPS**, con el gas al centro. Para
cancelar, CH5 al centro (ALT_HOLD). Si pierde el pad, el programa pone ALT_HOLD él mismo. Si imprime
`ALTURA DEL EKF NO CREIBLE`, cambiar a STABILIZE (CH5 a la izquierda). **No desarma**: el piloto desarma
al tocar.
```bash
ssh pi '~/dron_real/dron_real.sh stop'
```
```bash
bash ~/dron_f450/dron_real_prueba/traer_y_analizar.sh pi 1
```

## Comprobado aquí (19 nov, en la PC; el Pi no respondía)

- Los parámetros de la Pixhawk (`f450_20261112.param`) cumplen lo que pide el paquete: FLTMODE1/2–5/6 =
  STABILIZE/ALT_HOLD/GUIDED_NOGPS, `GUID_OPTIONS` 0, `GUID_TIMEOUT` 3, `WP_SPD_UP/DN` 2.5/1.5,
  `ATC_INPUT_TC` 0.1, 4.7.1. No hubo que cambiar nada.
- La calibración del paquete es la misma `calib.npz` que usamos.
- `verificar_instalacion.py`: detector OK. Solo falta picamera2, que en la PC es lo esperado.
- `autoprueba_anillo.py` (16 casos, de 1.2 a 0.10 m, desplazado e inclinado): el original detecta 14/16
  y con anillo 15/16. Con anillo el error mediano es 0.3 mm y el máximo 4.9 mm. A 0.35 m, con el ID 1
  fuera de la imagen, el original da 16 mm y con anillo 0.1 mm. *El render usa el mismo layout que el
  detector, así que el error real será el de la calibración del layout (~1–2 mm).*
- Lanzador con cámara y Pixhawk simulados: elige el detector correcto, aplica el centro del ID 2 medido,
  usa 14551 / `vz` / `auto`, y rechaza opciones de simulación (`--pert`).
- Las ruedas de Trixie (Python 3.13, aarch64) se bajan bien desde la laptop.

## Pendiente en el Pi (no se pudo probar)

- La instalación, picamera2 con la OV9281 a 60 fps / 4 ms / ganancia 2, y que `stream_vuelo` suelte la cámara.
- Que MAVProxy deje pasar los 50 Hz pedidos con `SET_MESSAGE_INTERVAL`. Con menos de 20 Hz el programa no vuela.
- El estimador `auto` necesita ~2 periodos (~16 s a 0.126 Hz) antes de sincronizar. La simulación probó
  0.1/0.2/0.3 Hz.
- La hora del Pi está mal, así que los nombres de los logs salen con fecha errónea. No afecta al control.
