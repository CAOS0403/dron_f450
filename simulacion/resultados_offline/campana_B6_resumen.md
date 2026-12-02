# Campaña B6 — resumen (1 dic 2026)

**Pregunta.** ¿La ventana de contacto (`--sync-modo tiempo_real`) reduce, además, la velocidad relativa al tocar
frente a no usarla? Evidencia de respaldo; la contribución ya está demostrada en vuelo.

**Respuesta corta.** Sí, frente a quitar la compuerta de velocidad: la mediana de |v_rel| baja de 0.33 a 0.25 m/s
(Hodges–Lehmann −0.066 m/s, IC 95 % −0.092 a −0.022; Wilcoxon pareado p = 0.007, 0.029 con Holm; menor en 17 de 20
pares). Frente a quitar el modelo del retardo del dron (B), la diferencia va en el mismo sentido (0.25 frente a
0.30 m/s, toques > 0.35 m/s: 3 frente a 9 de 20), pero no es significativa (p = 0.17; IC −0.138 a 0.021). En éxito no
hay diferencia significativa en ninguna comparación (19/20, 16/20, 17/20). Con n = 20 por brazo, eso no significa que
no haya efecto: los IC de las diferencias de éxito van de −6 a +29 pp (A − C) y de −2 a +35 pp (A − B).

## Trazabilidad
- Código: commit **`e7800ce0ffb2a19cfe163f8ef9890a4fe0d670fc`** (rama `campana-b6`; el mismo que fija el protocolo
  y el que quedó en `logs/B6/commit.txt` al empezar). Análisis: `tools/paquete_b6.py`.
- Protocolo fijado antes de correr: `campana_B6_protocolo.md`. Calibración: `campana_B6_calibracion.md`.
- Corridas: `campana_B6_corridas.csv` (60 filas); estadística: `campana_B6_estadistica.json`; logs en `logs/B6/{A,B,C}`.
- Ejecución: 1 dic 2026, 17:16–18:18, intercalado A/B/C por semilla (7001–7020); Gazebo + SITL relanzados cada
  15 intentos (4 sesiones). **No hubo fallas de entorno ni repeticiones** (60 intentos, 60 filas). No se cambió
  nada ni se agregaron corridas.

## Condición
Plataforma azar 0.2–0.5 Hz por ciclo, **10 cm** de carrera (`--amp 0.05`; la verdad de Gazebo da 10.0 cm), zigzag
X-Y, realismo B5 completo, `--fuente-z vz`, sin la frecuencia en el control, `--retardo-vz-extra 0` (la calibración
dio S = 0: T 0.30 s y τ 0.31 s en Gazebo frente a 0.30 / 0.33 s en vuelo; K 1.09 frente a 1.25, no corregible con
un retardo).

| Brazo | Opciones |
|---|---|
| A | `--sync-modo tiempo_real` (ventana completa) |
| B | A + `--rt-retardo-z 0 --rt-tau-z 0.02` (sin modelo del retardo del dron) |
| C | A + `--rt-v-contacto 5 --rt-v-contacto-max 5` (sin compuerta de velocidad) |

## Resultados por brazo (verdad de Gazebo)

| Brazo | n | Éxito (IC 95 % Wilson) | Tocó | \|v_rel\| mediana / p90 [m/s] | > 0.35 m/s | e_xy mediana / p90 [cm] | Espera en h_commit mediana / p90 [s] | Abortos/intento | t mediano [s] | Resultados | Fallas |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A: full window | 20 | 19/20 (76–99 %) | 20 | 0.25 / 0.36 | 3/20 (15 %) | 5.8 / 8.8 | 0.0 / 0.8 | 1.0 (lat 4, xy 3, comp 10, alt 3) | 11.6 | aterrizo 20 | e_xy>10cm 1 |
| B: no drone-delay model | 20 | 16/20 (58–92 %) | 20 | 0.30 / 0.47 | 9/20 (45 %) | 5.5 / 10.1 | 0.1 / 0.9 | 1.1 (lat 4, xy 7, comp 8, alt 3) | 9.8 | aterrizo 20 | e_xy>10cm 3, |v_rel|>0.6 1 |
| C: no velocity gate | 20 | 17/20 (64–95 %) | 20 | 0.33 / 0.42 | 6/20 (30 %) | 6.4 / 9.8 | 0.1 / 0.5 | 1.1 (lat 9, xy 5, comp 3, alt 5) | 9.4 | aterrizo 20 | |v_rel|>0.6 1, e_xy>10cm 2 |

| Comparación | Pares \|v_rel\| | Mediana \|v_rel\| (1º / 2º) | HL de la diferencia (IC 95 %) | r rank-biserial | 1º menor / 2º menor | Wilcoxon p (Holm) | Éxito 2×2 (ambos / solo 1º / solo 2º / ninguno) | Δ éxito (IC 95 % Newcombe) | McNemar p (Holm) |
|---|---|---|---|---|---|---|---|---|---|
| A vs C | 20 | 0.25 / 0.33 | -0.066 (-0.092 a -0.022) | -0.67 | 17 / 3 | 0.007 (0.029) | 17 / 2 / 0 / 1 | 10 pp (-6 a 29) | 0.500 (0.519) |
| A vs B | 20 | 0.25 / 0.30 | -0.055 (-0.138 a 0.021) | -0.35 | 11 / 9 | 0.173 (0.519) | 16 / 3 / 0 / 1 | 15 pp (-2 a 35) | 0.250 (0.519) |

Predicción en A (rt_v_rel_prev del último compromiso − v_rel real): n = 20, sesgo +0.011 m/s, RMS 0.078 m/s, mediana +0.007 m/s, correlación -0.02.

Abortos por tipo: lateral (e_xy), sin ventana X-Y, en el compromiso y por error de altura, contados en la salida de
cada intento. "Espera en h_commit" = `rt_t_ventana` del último compromiso.

![|v_rel| por brazo](campana_B6_vrel.png)

![Prevista contra real en A](campana_B6_prevista_vs_real.png)

## Lectura
- **A frente a C (prueba primaria).** Sin la compuerta, el dron se compromete igual de rápido (espera mediana
  0.1 s), pero toca más rápido: |v_rel| mediana 0.33 frente a 0.25 m/s y p90 0.42 frente a 0.36 m/s. La compuerta
  cuesta poco: la espera mediana en A es 0.0 s (p90 0.8 s) y el tiempo de aterrizaje sube de 9.4 a 11.6 s.
- **A frente a B.** Sin el modelo del retardo, la predicción subestima la velocidad al contacto: la prevista queda
  en −0.25 m/s (mediana) y la real en −0.31. Se ve en la cola: 9 de 20 toques > 0.35 m/s frente a 3 de 20 en A.
  La mediana de las diferencias pareadas no es significativa (p = 0.17). El efecto puede existir, pero este
  tamaño de muestra no lo resuelve.
- **Predicción en A.** `rt_v_rel_prev` del último compromiso frente a la v_rel real: sesgo +0.011 m/s, RMS
  0.078 m/s (n = 20). La predicción acierta en promedio, pero no ordena los intentos uno a uno (correlación
  −0.02). La compuerta solo deja pasar previstas entre −0.35 y −0.12 m/s, un rango angosto frente al error de
  ±0.08 m/s.
- **Éxito.** A 19/20 (76–99 %), B 16/20 (58–92 %), C 17/20 (64–95 %). McNemar p = 0.50 (A–C) y 0.25 (A–B).

## Fallas y causa probable
| Brazo, semilla | Falla | Causa probable |
|---|---|---|
| A 7014, C 7014, B 7007, B 7008, B 7012, C 7019 | e_xy 10.0–14.9 cm | deriva lateral en el compromiso, como en B5 (la semilla 7014 falla así en A y en C) |
| C 7013 | \|v_rel\| 0.94 m/s | contacto de Gazebo: el dron ya estaba posado (detector de posado, vz del EKF −0.06 m/s) y la verdad en el instante del contacto registra un rebote |
| B 7014 | \|v_rel\| 0.67 m/s | ídem: la vz del pad registrada es −0.49 m/s, imposible con el perfil (máximo 2π·0.5·0.05 ≈ 0.16 m/s), así que es un transitorio del contacto de Gazebo |

Las dos fallas por |v_rel| cuentan tal cual (protocolo). **Análisis post hoc, no planeado:** sin las semillas
7013 y 7014, A frente a C da p = 0.018 (18 pares) y A frente a B, p = 0.13. La conclusión no depende de esos dos
intentos.

## Limitaciones
- El pareo es por semilla de realismo; la fase de la plataforma al activar no se controla.
- K de Gazebo (1.09) es menor que en vuelo (1.25). Un dron que sobrerresponde, como el real, podría hacer más
  útil el modelo del retardo (brazo B); B6 no lo prueba.
- Oleaje pequeño (10 cm, |vz| del pad ≤ 0.16 m/s): la comparación vale para este régimen.

## Paragraph for the paper
> In a paired simulation campaign (Gazebo + ArduPilot SITL with the flight-calibrated F450 models: realistic
> telemetry, detection losses, attitude disturbance and a vertical response matched to flight, T = 0.30 s,
> τ = 0.31 s), we compared the full contact window against two ablations on a random 0.2–0.5 Hz, 10 cm platform
> with X-Y zigzag, using the same 20 realism seeds per arm (60 landings, interleaved, protocol fixed before
> running). Removing the velocity gate raised the touchdown relative speed: median |v_rel| 0.33 vs. 0.25 m/s with
> the window (Hodges–Lehmann difference −0.066 m/s, 95 % CI −0.092 to −0.022; paired Wilcoxon p = 0.007, 0.029
> after Holm correction over four tests; lower in 17 of 20 pairs). This came at little cost in time: median wait
> at the commit height 0.0 s, landing time 11.6 vs. 9.4 s. Removing the drone-delay model from the prediction
> shifted the distribution in the same direction (median 0.30 m/s; 9 vs. 3 of 20 touchdowns above 0.35 m/s), but
> the paired difference was not significant (p = 0.17, 95 % CI −0.138 to 0.021). Success rates did not differ
> significantly (19/20, 16/20 and 17/20; McNemar p ≥ 0.25). With 20 pairs per comparison, these non-significant
> results do not rule out an effect. In the full window, the predicted relative speed at the last commit had a
> bias of +0.011 m/s and an RMS error of 0.078 m/s against ground truth.
