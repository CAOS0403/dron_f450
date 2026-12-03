# Vuelos del jueves 26 nov 2026: sesiones 148–168

Etiqueta: `rt ajuste25 vpadlim posado +anillo`. Copiado de la Pi el 2 dic; en la Pi no se borró ni se cambió nada.

## Contenido
| Carpeta | Qué es |
|---|---|
| `grabador/sesion_148` … `sesion_168` | Sesiones del grabador a 50 Hz (`~/grabador_vuelo/datos`) |
| `dron_real/` | Consolas y CSV de `aterrizaje_real.py --tiempo-real` (`~/dron_real/logs_real`). `resumen.csv` trae solo las filas de este día |
| `codigo_pi/` | El código de aterrizaje de la Pi, su diff contra main y `comparacion_con_repo.txt` |

El `aterrizaje_tiempo_real.py` que voló es igual a main. Por eso `aterrizaje_tiempo_real.diff` está vacío.

Las horas de la Pi son falsas y se repiten entre arranques. Cada archivo se ligó a su sesión así:
- los CSV, por su `t` (= t_mono);
- las consolas, por su inicio y su fin, y por los CSV que mencionan.

## Sesiones
| Ses | Duración | Qué pasó | Consolas | Intentos |
|---|---|---|---|---|
| 148 | 217 s | Bajo voltaje (`0x50000`), no se armó | — | 0 |
| 149 | 410 s | Se armó al final (11 s) | 124656 | 0 |
| 150–155 | 33–323 s | Reinicios en cadena: 150–152 con bajo voltaje (152 con `0x50005`); la Pi se cae al armar | 125044, 125057, 125121, 125304 (*) | 0 |
| 156–157 | 222 / 527 s | Sin armar. Prueba de alimentación en banco | 130126 (157 o 158) | 0 |
| 158 | 391 s | 3 armados cortos | 130415 | 0 |
| 159 | 173 s | Nada | — | 0 |
| 160 | 994 s | 4 vuelos | 130604, 130919, 131451 | 3: 2 aterrizó, 1 cancelado |
| 161 | 202 s | 2 vuelos | 132103 | 3: 1 aterrizó, 1 devuelto, 1 cancelado |
| 162 | 857 s | 4 vuelos | 132121, 132821, 133024, 133302 | 6: 4 aterrizó, 1 devuelto, 1 cancelado |
| 163 | 323 s | 2 armados | 133106 | 1: sin pad (sin CSV) |
| 164 | 624 s | 4 armados | 133718, 134004, 134235 | 3: 3 aterrizó |
| 165 | 1295 s | 6 vuelos | 134722, 135039, 135443, 135912, 140253, 140512 | 6: 5 aterrizó, 1 cancelado |
| 166 | 1155 s | 9 vuelos | 140634, 140837, 141058, 141810, 142051, 142315 | 8: 4 aterrizó, 2 devuelto, 2 cancelado |
| 167 | 167 s | 1 vuelo | 142156 | 1: aterrizó |
| 168 | 14 s | Bajo voltaje | — | 0 |

**Total:** 31 intentos, 19 aterrizajes.

(*) Estas consolas solo esperan al dron; no tienen intentos. Con el reloj repetido no se puede saber a cuál de las sesiones 150–155 pertenece cada una.
