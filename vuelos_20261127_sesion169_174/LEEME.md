# Vuelos del viernes 27 nov 2026: sesiones 169–174 (con los 5 vuelos Vicon)

Etiqueta: `rt ajuste27 +anillo`. En la 170 también hay pruebas `rt suave ff0.3 wn0.8`, con y sin anillo. Copiado de la Pi el 2 dic; en la Pi no se borró ni se cambió nada.

## Contenido
| Carpeta | Qué es |
|---|---|
| `grabador/sesion_169` … `sesion_174` | Sesiones del grabador a 50 Hz. Ojo: `sesion_174` es el encendido de la descarga (2 dic) y seguía grabando al copiarla |
| `dron_real/` | Consolas y CSV de `aterrizaje_real.py` (`~/dron_real/logs_real`). `resumen.csv` trae solo las filas de este día |
| `codigo_pi/` | `aterrizaje_tiempo_real.py`: la versión que voló (`.v27nov_punto11` en la Pi). Con ella, su diff contra main, el archivo activo en la Pi y `comparacion_con_repo.txt` |

> **El archivo activo en la Pi no es el que voló este día.** Los CSV de las sesiones 169 y 170 traen las columnas `rt_nivel` y `rt_subida`, que solo escribe `.v27nov_punto11`.
> El activo es la versión del 26 (igual a main). Se cambió en la sesión 171, después de los vuelos.

## Sesiones
| Ses | Duración | Qué pasó | Consolas | Intentos |
|---|---|---|---|---|
| 169 | 1528 s | 8 vuelos (motores: 33, 46, 47, 33, 38, 55, 45, 102 s). Los últimos 3 son **V1, V2 y V3 de Vicon** | 150352, 150843, 151047, 151245, 151514, 151821, 151937, 152146, 152419 | 14: 6 aterrizó, 5 devuelto, 2 cancelado, 1 altura inconsistente |
| 170 | 1875 s | 2 vuelos (111 y 103 s): **V4 y V5 de Vicon** | 152818, 153901, 153952, 154528, 154612 | 6: 1 por tiempo (V4), 2 devuelto, 2 cancelado, 1 sin pad |
| 171 | 560 s | Sin vuelo (`PreArm: RC not found`). Aquí se cambió el código | 155951, 160037, 160126 | 0 |
| 172 | 399 s | El grabador nunca recibió HEARTBEAT de la Pixhawk | — | 0 |
| 173 | 12 s | Bajo voltaje (`0x50000`) | — | 0 |
| 174 | — | Encendido de la descarga del 2 dic (como la 147) | — | 0 |

Las fechas de 171–173 no son seguras. Solo se sabe que vienen después de la 170, con los relojes encadenados.

## Vuelos Vicon (`vuelos_20261128_vicon`)
| Vicon | Hora (CST) | En el aire (Vicon) | Sesión, t de inicio de motores | Motores encendidos | CSV |
|---|---|---|---|---|---|
| V1 | 20:21 | 60 s | 169, t 1098 | 55 s | 152000 (devuelto), 152027 (aterrizó) |
| V2 | 20:24 | 43 s | 169, t 1262 | 45 s | 152242 (aterrizó) |
| V3 | 20:26 | 98 s | 169, t 1402 | 102 s | 152514 (cancelado), 152523 (altura inconsistente) |
| V4 | 20:32 | 108 s | 170, t 121 | 111 s | 152856 (tiempo) |
| V5 | 20:51 | 137 s | 170, t 1263 | 103 s | 154759, 154905 (devuelto); 154836, 154929 (cancelado) |

Cómo se emparejaron:
- Los motores encendidos salen de `SERVO_OUTPUT_RAW` (servo1 > 1250).
- Los tiempos en el aire coinciden con Vicon (V5 menos).
- De V4 a V5 hay 1139 s entre los bags de Vicon y 1142 s en la sesión 170.
- Entre V3 y V4 hubo un apagado de la Pi (cambio de batería), así que esa separación no se puede comparar.
