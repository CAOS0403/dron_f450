# Historia y estado: qué se usó, qué cambió y qué se dejó de usar

Escrito el 29 nov 2026 a partir de `main` en `a65d61a`, sus análisis de vuelo y las ramas `alberto/*`.

## Qué se usó al final

| Parte | Usado desde el vuelo 120 (23–24 nov) | Nota |
|---|---|---|
| Control | `dron_real_prueba/pi/scripts/aterrizaje_tiempo_real.py` sobre `aterrizaje_pd_ff.py` | El segundo no se modificó; el primero es una capa encima |
| Lanzador | `pi/dron_real.sh volar-rt` → `pi/real/aterrizaje_f450.py` | Equivale a `--volar --tiempo-real` |
| Detector | `pi/real/detector_anillo.py`: IDs 1, 2 y anillo 10–17 | Por defecto desde el 23 nov por la noche |
| Registro | `registro_seguro.py`, `video_f450.py`, grabador de vuelo | Los logs sobreviven a un corte de la Pi |
| Protección | `GUID_TIMEOUT = 1` y piloto a ALT_HOLD | `failsafe_pi.lua` **no** quedó activo: la Pixhawk 1 no tiene RAM suficiente |
| Plataforma | `plataforma_oleaje_zigzag_azar` | Según `plataforma_arduino/LEEME.md`, cargado el 23 nov; ver contradicciones |

Los vuelos del 28 nov (Vicon) no registran qué versión del control corrió.

## Qué cambió y por qué

| Fecha | Cambio | Motivo |
|---|---|---|
| oct – 12 nov | `precland.py` → `hover_1m.py` → `aterrizar.py` v1, v2 y v3 | De hover a aterrizaje; v3 sube y reintenta en vez de bajar a ciegas |
| 10–12 nov | Pixhawk remontada, `cam_yaw` 180°, enlace por UART | Vibración, signo del error y apagones al conectar USB |
| 13 nov | Anillo de 8 marcadores y detector rápido | No perder el pad cerca del contacto |
| 13 nov | v4 (contacto suave) y v6 (ajuste vertical, sin volar a esa fecha) | El contacto era brusco, 0.34–0.57 m/s |
| 19 nov | `aterrizar.py --modo osc`; llega el control de la simulación (`dron_real_prueba`) | Plataforma que oscila en Z |
| 20 nov | Vuelos 256/257 con `aterrizar.py`: aterrizaje y accidente | Oscilación de ±10° a ~0.65 Hz; además la Pi se apagó |
| 23 nov | Se vuela `dron_real`; primero con sincronía por fase | Más estable (±1° en la sesión 108) |
| 23 nov | Fase → **tiempo real** | La fase no actuó en 116/119 y el profesor pidió no depender de la frecuencia |
| 23 nov | Anillo por defecto | 116/119 volaron sin él porque había que pedirlo |
| 23 nov | Arduino original → `max` / `barrido` / `azar` | Oleaje no periódico |
| 23 nov (noche) | Ajuste vertical (punto 7): feedforward acotado, Kpos 0.8, límite de acercamiento | Toques rápidos y lazo vertical oscilante; voló en 137–147 |
| 24 nov | Detección de posado (8) y desarme automático (9) | Seguía mandando bajar ya posado; volaron en 137–147 |
| 25 nov | Punto 10: límite y posado tolerante al rebote | Solo compilado, **no probado en vuelo según el análisis** |

Detalle hasta el 13 nov: `aportacion_reporte_SO2/02_historial_y_reportes/HISTORIAL_TECNICO.md`. Cambios de la
simulación: `simulacion/real/CAMBIOS_PARA_CARLOS.md`.

## Qué se dejó de usar

| Qué | Dónde | Reemplazo o motivo |
|---|---|---|
| `aterrizar.py`, `aterrizaje_logic.py`, `aterrizaje_osc_logic.py` | `codigo_pi/` | `dron_real`; último uso hallado: 20 nov |
| `aterrizaje_logic_v3.py`, `_v4.py`, `pad_aruco_v1.py` | `codigo_pi/` | Versiones anteriores del propio `aterrizar.py` |
| `precland.py`, `landing.py`, `hover_1m.py` | `f450_para_alberto/`, `pi_respaldo/` | Primeros controles |
| Sincronía por fase (`--sync-modo fase`) | `aterrizaje_pd_ff.py` | Tiempo real; sigue disponible como comparación (`volar`) |
| Detección solo con IDs 1 y 2 | opción `--sin-anillo` | Detector con anillo |
| `failsafe_pi.lua` | `dron_real_prueba/pixhawk/` | Funcionó en SITL; no cabe en la Pixhawk 1 |
| `oleaje_arduino_v2`, `plataforma_oleaje_zigzag` | `plataforma_arduino/original/` | Versión `azar` |
| `plataforma_oleaje_zigzag_max`, `_barrido` | `plataforma_arduino/` | Pasos previos a `azar`; `max` consta como no probado en hardware |
| `dron_f450_sim/` | `f450_para_alberto/`, `pi_respaldo/` | Copias viejas; la vigente es `simulacion/` |
| Parches `*.antes*` | `vuelos_*/analisis/` | Respaldos de lo que voló antes de cada ajuste |

`codigo_pi/` y `pi_respaldo/mav/` coinciden en los 9 archivos de control comparados.

## Copias que se podrían borrar (no se borró nada)

Comprobado comparando contenido:
- `aportacion_reporte_SO2.zip` (26 MB): sus 83 archivos son idénticos a los de la carpeta.
- `f450_para_alberto/dron_f450_sim.zip`: sus 41 archivos son idénticos a los de la carpeta.

`dron_real_prueba.zip` difiere en `README.md`, así que conserva la entrega original del 19 nov. Los demás zip de
`f450_para_alberto/` no se compararon. Borrarlos de `main` no reduce el historial de git.

## Ramas sin fusionar

| Rama | Qué tiene | Estado |
|---|---|---|
| `alberto/campana-b5v2` (incluye B5) | `COMPARACION_REAL_SIM.md` y campañas B5 y B5v2 | [PR 4](https://github.com/CAOS0403/dron_f450/pull/4) abierto, 23 commits sobre `main`. Es la comparación vuelo–simulación más completa |
| `alberto/campana-b5` | Campaña B5 | [PR 3](https://github.com/CAOS0403/dron_f450/pull/3) abierto, 20 commits sobre `main` |
| `alberto/revision-paper` | Opciones `--px-ref-z` y `--semilla` | 9 commits; sin efecto con los valores por defecto |
| `alberto/union-xy` | Solo `.gitignore` | [PR 2](https://github.com/CAOS0403/dron_f450/pull/2) abierto, 1 commit |
| `alberto/vuelo-real`, `alberto/integracion-simulacion` | — | Ya están en `main` |

## Contradicciones abiertas

El equipo debe resolverlas antes de citar estos números:

1. **Movimiento de la plataforma en 120–147.** `vuelos_20261124_sesion133_136/analisis/ANALISIS.md` supone 0.126 Hz y
   ≤ 0.05 m/s. `COMPARACION_REAL_SIM.md` (rama `campana-b5v2`) la midió en vuelo: oleaje al azar, ~0.32–0.34 Hz y
   |vz| p95 de 0.18–0.21 m/s, y dice que la etiqueta "osc 0.126" quedó de antes. El Arduino `azar` y los datos Vicon
   (P95 de 0.10–0.14 m/s) apoyan lo segundo.
   - Las velocidades de toque de esos análisis son del dron, no relativas a la plataforma.
   - El punto 10 (`--rt-v-pad-lim 0.05`) se justificó con esa suposición: revisarlo antes de volarlo.
2. **Conteo de aterrizajes.** Los análisis de vuelo dan 16 (133–136) y 6 (137–147); la comparación da 15 y 5. Probablemente cuentan
   distinto los casos en que la Pi se apagó al tocar.
3. **Código en la Pi el 24 nov.** El archivo bajado no tiene el desarme (punto 9), pero las consolas muestran que actuó.
4. **Vicon.** Contacto en la plataforma: V2 y V3 (en V3 el dron se deslizó ~2 s después). V1 es dudoso; V4 acabó en el
   piso y V5 no aterrizó en la plataforma.

## Riesgos que siguen abiertos

- **Alimentación de la Pi:** 6 apagones en vuelo en las sesiones 133–143, también arranques con bajo voltaje en banco.
  Los análisis piden un BEC dedicado de ≥ 5 A.
- **Batería:** hasta 9.3 V en vuelo; piden cortar a ~10.5 V en reposo.
- **Hora de la Pi falsa:** los nombres `*_1023_*` no sirven para ordenar vuelos; usar el número de sesión.
