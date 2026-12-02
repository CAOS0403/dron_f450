# Recalibración de los modelos de realismo con los vuelos del F450 (Fase 2 de B5, 25 nov 2026)

Datos: vuelos del 23–24 nov, de 120 a 146, con el control de tiempo real y el pad con anillo (604 s con el script
mandando). Receta: `tools/analizar_vuelos_reales.py` y `tools/comparar_vuelo_sim.py`, aplicadas igual al vuelo y a
la simulación. Contexto y atribución: `COMPARACION_REAL_SIM.md`.
Implementación: `scripts/realismo_b5.py`, que es solo de simulación y no modifica `aterrizaje_pd_ff.py` (idéntico
al de la Pi). Se activa con `scripts/aterrizaje_sim_f450.py --realismo b5` en Gazebo, que es el valor por defecto
de `tools/campana_gazebo.py`, y con `tools/prueba_offline.py --realismo b5` en la prueba offline.
`--realismo b4` deja los modelos anteriores.

## Valores anteriores y nuevos

| Modelo | B4 (antes) | B5 (nuevo) | Fuente del valor nuevo |
|---|---|---|---|
| `--retraso-f450` (retención de telemetría) | 1.2 retenciones/s de 0.10–0.30 s (banco, 9 nov): p95 de 170 ms | **0.10/s, con los largos de los picos medidos** (mediana 0.23 s): p95 de 19–21 ms | vuelo: 60 retenciones > 50 ms en 604 s; p95 de 22 ms |
| `--perturbacion-f450`: sesgo | 0.064 m/s² por eje | 0.064 (sin cambio) | vuelo: 0.03–0.06 |
| `--perturbacion-f450`: aleatoria | 0.10 m/s², 1 s de correlación (hover del 12 nov, ajuste lineal) | **0.12 m/s², 0.2 s** | vuelo: desviación de 0.073–0.097 y correlación de 0.18–0.21 s con la receta; la sd se calibró en Gazebo hasta dar la misma métrica (tabla de abajo) |
| Respuesta vertical en Gazebo (nuevo) | sin retardo extra: T 0.23 s | **+0.08 s de retardo en el empuje**: T 0.28–0.33 s | vuelo: T 0.31 s, τ 0.30 s (vcU → vU, 33 intentos) |
| Respuesta vertical offline | kv_z 3.0, tau_z 0.12: T 0.22 s, τ 0.35 s | **kv_z 4.0, tau_z 0.08, retardo extra 0.10 s**: T 0.30 s, τ 0.33 s | ídem |
| Escala por marcador (nuevo, **estimado**) | lo que da Gazebo: salto ID1→ID2 de −1.0 % | **ID 2 ×0.958 (ruido 1.35 %), anillo ×0.974 (2.3 %), ID 1 ×1.0 (0.5 %)**: salto de −5.6 % | vuelo: salto ID1→ID2 de −5.2 % (sd 5 %) e ID1→anillo de −3.2 %. Se toma el ID 1 como referencia; la escala absoluta no se midió |
| `--perdida-f450` | 5 % en ráfagas de 2.2 cuadros | sin cambio | con la retención corregida, los huecos ya coinciden con el vuelo |
| `--ruido-f450` | medido el 3 nov | sin cambio | — |
| Plataforma "como en vuelo" (nuevo) | seno de 25 cm a 0.1/0.2/0.3 Hz | **azar de 0.20–0.50 Hz por ciclo y 15 cm de carrera** (`--perfil azar --amp 0.075`) | Arduino `plataforma_oleaje_zigzag_azar.ino`; carrera indicada por Alberto (25 nov). Da \|vz\| p95 de 0.20 m/s; vuelo: 0.18–0.21 |
| Zigzag X-Y | 1.60 × 0.90 m a 0.10 m/s | sin cambio | la velocidad del carro real **no está medida**; el dron no tiene posición X-Y absoluta |
| Pad en Gazebo | anidado, 0.30 m | **con anillo, 0.32 m** (layout medido del 19 nov) y el detector del dron | hardware |

La perturbación de B4 (0.10 m/s² con 1 s de correlación) producía mucho más error lateral que la de ahora: con
la misma sd, la correlación de 1 s mueve al dron unas 5 veces más que la de 0.2 s.

## Calibración de la sd de la perturbación (Gazebo, plataforma azar de 15 cm + zigzag, código ajuste23, 6 intentos pareados)

| sd [m/s²] (τ 0.2 s) | Desviación medida (receta) | Correlación [s] | e_xy al tocar, mediana [cm] | Abortos laterales por intento |
|---|---|---|---|---|
| 0.09 (8 intentos, sin escala por marcador) | 0.061 (0.052–0.076) | 0.26 | 4.3 | 0.1 |
| **0.12** | **0.077 (0.071–0.085)** | 0.24 | 6.2 | 1.0 |
| 0.18 | 0.078 (0.068–0.117) | 0.24 | 8.7 (2/6 > 10 cm) | 0.5 |
| Vuelo (120–146) | 0.088–0.097 (0.073 en 116/119; 0.21 en 137–146) | 0.18–0.21 | 4.1–4.4 | ~0.55 |

Se eligió 0.12: es la más baja que lleva la métrica al rango del vuelo, y con 0.18 el e_xy al tocar ya queda peor que
en vuelo. Con 6 intentos la incertidumbre es grande; la campaña B5 dará más datos.

## Reproducción del vuelo (Gazebo B5 con el código que voló, plataforma azar de 15 cm + zigzag)

| Métrica | Vuelo rt 23nov | Gazebo B5, rt 23nov (8) | Vuelo rt ajuste23 | Gazebo B5, ajuste23, sd 0.12 (6) | B4 (antes) |
|---|---|---|---|---|---|
| Retardo vertical T [s] | 0.31 (0.26–0.36) | 0.33 (0.20–0.37) | 0.29 | 0.30 (0.20–0.34) | 0.23 |
| τ vertical [s] | 0.35 | 0.34 | 0.30 | 0.38 | 0.30 |
| Edad de la telemetría, p95 [ms] | 16–22 | 21 | 16 | 19–21 | 171 |
| Huecos de detección > 0.25 s por minuto | 2.9 | 2.2 | 2.9 | 3.1 | 20.5 |
| Poses nuevas por segundo (lazo) | 37 (26–43) | 40 | 35 | 42 | 30 |
| Salto de h_cam al cambiar de marcador, p90 [cm] | 4.5 | 0.95 (sin el modelo de escala) | 5.1 | 3.7 | 4.7 |
| Cambio ID1→ID2, media | −5.2 % | −1.0 % (sin el modelo) | | −5.6 % | |
| \|vz\| p95 de la plataforma [m/s] | 0.18 | 0.19 | 0.21 | 0.20 | — |
| Desviación de la perturbación [m/s²] | 0.088–0.097 | 0.057 (sd 0.09) | 0.21 | 0.077 | 0.25 |
| Abortos por intento | 1.4 | 1.4 | 2.0 | 2.3 | 3.4–5.0 |
| Abortos por error de altura | 13 de 25 | 8 de 11 | | 6 de 14 | casi ninguno |
| v_rel al tocar [m/s] (vuelo: vU − vz del pad; Gazebo: verdad) | −0.41 (−0.52 a −0.26) | −0.34 (−0.62 a −0.20) | −0.27 (n=2); vU −0.30 | −0.26 (−0.39 a −0.10); 1 de 6 en −0.63 | −0.33 |
| e_xy al tocar [cm] | 4.1 | 4.3 | 3.9 | 6.2 | 7.6 |
| Margen de fase con la receta | 30.1° / 26.5° | 26.3° | 36.6° | 20.6° | 24.8° |

**Veredicto:** la simulación reproduce el vuelo en lo vertical (retardo, abortos por altura, toques rápidos con el
código del 23 nov), la telemetría, la detección, los saltos de marcador y el movimiento de la plataforma. En lo
lateral queda algo más exigente que el vuelo: e_xy al tocar de 6 cm frente a 4 cm, con más abortos laterales.
**Sigue sin medir:** la velocidad del zigzag real, la escala absoluta de cada marcador, el efecto suelo y la masa.

Logs: `logs/B5_verif/` (rt23nov y ajuste23 con sd 0.09) y `logs/B5_calib/` (sd 0.12 y 0.18). Las semillas de
realismo son pareadas por intento (`--semilla-base`).
