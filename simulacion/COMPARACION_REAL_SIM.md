# Comparación del F450 real con la simulación (Fase 1 de la campaña B5)

Fecha: 25 nov 2026. Rama `campana-b5` (worktree `~/dron_f450`), creada desde `github/main` 9e3913e.
Fuentes: vuelos del 23–24 nov en `vuelos_2026112*/` (logs del lazo `aterrizaje_*.csv`, consolas y `resumen.csv`),
los ANALISIS.md de Francisco, los commits del remoto y la campaña B4 (`~/dron_f450_sim/logs/B4`, commit 8e29577).

Formato de las métricas: mediana (p10–p90, n). Cada número se puede reproducir con los comandos de la sección 6.

---

## 0. Resumen

1. **El código que voló al final es el de `github/main`.** `aterrizaje_pd_ff.py` es idéntico al de B4 (blob 116e521).
   Lo nuevo es la capa `aterrizaje_tiempo_real.py`, que agrega Kalman Singer sin frecuencia, ventana de contacto en
   cada ciclo, ajustes del lazo vertical, detección de posado y desarme, y además el detector con anillo.
   El modo de B4 (sincronía por fase) solo voló en 116/119.
2. **La plataforma real no es la de la sección 1 de CLAUDE.md.** Desde el vuelo 120 se movió con oleaje al azar:
   frecuencia equivalente de 0.32 Hz (0.20–0.45), carrera de ~8–10 cm (desviación de 3.4 cm) y |vz| p95 de 0.18 m/s.
   La etiqueta "osc 0.126" de los logs quedó de antes y no describe la plataforma. En 116/119 sí fue de ~0.10–0.15 Hz.
3. **En vuelo se aterriza bastante más que en B4.** Con el criterio de CLAUDE.md (10 cm y 0.6 m/s), la capa de tiempo
   real logró 18/21 (IC95 65–95 %) con el código del 23 nov y 5/7 con el del 24. B4 tuvo 28/60 (35–59 %).
   La diferencia viene de la prueba (plataforma más suave), del código (rt contra fase) y de tres modelos de
   realismo que resultan **pesimistas** frente al vuelo: perturbación horizontal, pérdida de detección y retraso de
   la telemetría.
4. **Donde el vuelo es peor que la simulación es en lo vertical.** El retardo del lazo vertical es de 0.30 s, frente a
   0.23 s en Gazebo. |v_rel| al tocar: mediana de 0.41 m/s con la capa del 23 nov (rt 23nov), y 9 de 20
   aterrizajes por encima de 0.35 m/s, que es el objetivo del equipo; aun así, todos quedaron por debajo de 0.6 m/s.
   La causa es la sobreamplificación vertical del compromiso, que ataca el ajuste del 23 nov (rt ajuste23:
   1 de 5 por encima de 0.35 m/s; vU mediana de 0.30 m/s).
5. **La planta de actitud coincide.** Con la misma receta, T, τ y K del vuelo quedan dentro del rango de la simulación;
   el margen de fase del vuelo es de 22–37°, frente a 22–25° en la simulación.

---

## 1. Inventario: qué código voló en cada vuelo

La versión se identificó por lo que dejó cada intento (`tools/analizar_vuelos_reales.py`, función `version`), sin
depender de las notas: columnas `rt_*` en el CSV = capa de tiempo real; columna `rt_lim_vz` = ajustes del 23 nov
(punto 7); "posado:" en la consola = punto 8; "DESARMO" en la consola = punto 9.

| Fecha | Sesiones | Código (capa / detector) | Lanzador y config | Plataforma (medida, §3) | Intentos | Desenlace |
|---|---|---|---|---|---|---|
| 20 nov | 092–093 | `aterrizar.py` de Carlos (no es nuestro control) | — | — | — | se excluye (ver `vuelos_20261120_1610/analisis`) |
| 23 nov | 108 | B4 fase, IDs 1–2 | `aterrizaje_real.py --config config_f450.json` | — | 2 | 1 cancelado, 1 sin datos (reinicio de la Pi) |
| 23 nov | 116, 119 | **B4 fase** (`aterrizaje_pd_ff.py` = 8e29577), IDs 1–2 | ídem, `--volar` | ~0.10–0.15 Hz, desv. 0.8–2.1 cm | 3 | 2 aterrizó, 1 cancelado |
| 23 nov | 121–132 | **rt 23nov** (`.antes_ajuste`, sha f63c837), anillo (detector `.antes`) | `aterrizaje_f450.py --tiempo-real` | azar | 7 | 5 aterrizó, 1 Pi apagada, 1 cancelado |
| 24 nov | 133–136 | **rt 23nov** (mismo código; lo confirma la ausencia de `rt_lim_vz`) | ídem | azar | 20 | 15 aterrizó, 3 cancelado al activar, 1 devuelto, 2 Pi apagada |
| 24 nov | 137–146 | **rt ajuste23** (puntos 7, 8 y 9 = `github/main` 969592), detector f45d458 | ídem, etiqueta "rt ajuste23 desarme" | azar | 9 | 5 aterrizó, 1 cancelado por el piloto (29.7 s), 1 devuelto, 2 Pi apagada |

**Contradicción resuelta:** `codigo_pi/comparacion_con_repo.txt` dice que la Pi tenía el código sin el punto 9
(desarme). Sin embargo, 4 consolas de 137–146 imprimen `quieto 0.5 s ...: DESARMO`, y una imprime `posado:`
(punto 8). Por lo tanto, esos vuelos sí corrieron el punto 9, y la copia `codigo_pi/` se tomó después de quitarlo.
En la simulación, el punto 9 solo actúa después del contacto y no cambia ninguna métrica.

**Config que voló:** `real/config_f450.json` (no `config_dron.json`). Solo cambia `pad.centro_chico_m` medido
(−14.75, +15.73) mm y `pad.anillo_layout`. Los valores de hardware son los mismos.

---

## 2. Diferencias de código: B4 (8e29577) → lo que voló (`github/main`)

| # | Cambio | Clase | Dónde | Por qué (fuente) |
|---|---|---|---|---|
| 1 | Capa `aterrizaje_tiempo_real.py` (subclase de `Aterrizaje`; con `--tiempo-real` / `--sync-modo tiempo_real`) | (a) | `scripts/`, `pi/scripts/` | 116/119: la sincronía por fase nunca actuó (esperó 16.6 s y bajó por respaldo); el profesor pide control sin identificar frecuencia ("caso lancha") — README de `dron_real_prueba` §9, `prompts_agentes/01` |
| 2 | Z del pad con Kalman Singer (τ 1.5 s, σa 0.4 m/s²), nunca armónico; `EstimadorFase` solo para el log | (a) | capa, punto 1 | ídem |
| 3 | Bajada continua siguiendo h_rel a 0.25 m/s, sin altura de espera | (a) | capa, punto 2 | ídem |
| 4 | Ventana de contacto evaluada en cada ciclo a h_commit: e_xy ≤ 6 cm, v_rel_xy ≤ 0.2, vz_pad ≥ −0.10, \|a_pad\| ≤ 0.6, v_rel prevista ≤ 0.35 (se relaja hasta 0.50 tras 10 s); si no se cumple, sostiene h_commit | (a) + (b) | capa, punto 3 | ídem |
| 5 | Compromiso a 0.25 m/s (antes 0.35) | (b) | `--rt-v-commit` | con 0.35, la v_rel prevista con el pad quieto ya es ~0.42 (§9 punto 4) |
| 6 | Ajuste vertical: FF de la vz del pad 0.5 (antes 1.0) y acotado a ±0.15 m/s; Kpos_z 0.8 1/s (antes 1.22); límite de acercamiento aplicado al comando, clip(h/0.8, 0.25, 0.45); predicción 0.34 s + 0.30 s (antes 0.3 + 0.5) | (b) | capa, punto 7 | sesiones 125–128: oscilación vertical de ~2–2.5 s, 5 abortos, v_rel de −0.42 y −0.53 (`ANALISIS` 120–132) |
| 7 | Detección de posado: si en el compromiso la vz del EKF ≈ 0 durante 0.3 s mandando bajar, el pad se fija a la altura de las patas | (a) | capa, punto 8 | 121045 y 121509: contacto declarado 2.6–3.1 s tarde porque el Singer extrapoló el pad hacia abajo sin mediciones (`ANALISIS` 133–136) |
| 8 | Desarme automático tras el contacto (\|vz\| < 0.10 m/s durante 0.5 s) | (d) | capa, punto 9 | dejar de depender del piloto al tocar (24 nov) |
| 9 | `detector_anillo.py`: pose combinada con todos los ArUcos visibles (ID 1, ID 2 y anillo 10–17, layout medido); con ≥ 2 marcadores; escala del ID 2 solo | (a) | `real/` | cerca del pad el ID 1 sale de la imagen; el anillo sigue dando el centro (§9 punto 6) |
| 10 | Pad con anillo de IDs 10–17 (30 mm), `pad_layout_20261119.json` medido, ID 2 de 19.44 mm, centro del ID 2 medido | (c) | `real/`, `config_f450.json`, `pad_anillo.png` | pad físico nuevo (19 nov) |
| 11 | `aterrizaje_f450.py` (anillo por defecto, `--sin-anillo`), `registro_seguro.py` (fsync), `video_f450.py`, `prueba_camara_f450.py`, `dron_real.sh` (volar / volar-rt / seco) | (d) | `pi/real/` | las sesiones 116/119 corrieron sin anillo sin dejar rastro; los apagones de la Pi perdían el intento (commit b118d2c) |
| 12 | `GUID_TIMEOUT` 3 → 1 s; `failsafe_pi.lua` probado en SITL, pero `SCR_ENABLE 0` (sin RAM en el Pixhawk 1) | (c) + (d) | Pixhawk | la Pi se apagó en vuelo (sesión 127); §9.3 |
| 13 | Alimentación: la Pi se apaga en vuelo (4 de 36 intentos), `throttled=0x50000`, batería hasta 9.3 V | (c) hallazgo | — | BEC dedicado pendiente (`ANALISIS` 133–136). No se simula |
| 14 | `prueba_offline.py`: `--anillo`, `--retardo-z-extra`, `--escala-vz`, `--retardo-cam-extra` (por defecto no cambian nada) | infra | `tools/` | reproducir la respuesta vertical (0.3–0.4 s + 0.4 s) y el falso movimiento del pad de los vuelos (`ANALISIS` 120–132) |
| 15 | `campana_tiempo_real.py` (A/B fase / rt offline, `lab` / `irreg` / `irreg_fuerte`) | infra | `tools/` | README §16 |
| 16 | Arduino: `original` (polea a 1/3 de carrera = 77 mm, ~0.13 Hz; zigzag recta de 2 s + giro de 3 s), `max` (0.47 Hz, sin probar), `barrido` (0.2→0.5→0.2 Hz), **`azar`** (0.20–0.50 Hz por ciclo, pasos de 0.01, cambia en el extremo); el 24 nov el zigzag de `azar` pasó a ida y vuelta de 5 rectas (PWM ~181, 3.33 s) + 4 giros en su eje (PWM 255, 3 s) | (e) | `plataforma_arduino/` | observación del profesor: oleaje no periódico; rectas más lentas porque los tirones se veían como saltos del pad (comentario del .ino, commit d10aaab) |
| 17 | Lanzador `aterrizaje_real.py` rechaza toda opción de solo simulación; consola en `logs_real/` | (d) | `real/` | rama vuelo-real (Alberto, 20 nov) |

Sin cambios: ganancias X-Y (ωn 1.0, ζ 0.9, Ki 0.3, ±8°), alturas `h_hover`/`h_commit`, abortos laterales, pad perdido →
ALT_HOLD, calibración de la cámara y `sitl/*.parm` (solo cambian las rutas de los comentarios).

---

## 3. Movimiento de la plataforma en vuelo (medido)

Z del pad = altura integrada del dron − h_cam·cos(roll)·cos(pitch), en cuadros con detección nueva, sin tendencia.
**Validación con B4** (verdad de Gazebo): la receta recupera 0.100/0.200/0.303 Hz y la vz del pad al tocar con
0.057 m/s RMS de error.

| Grupo | Desv. en la banda 0.15–1 Hz [cm] | Frecuencia equivalente por cruces [Hz] | \|vz\| p95 [m/s] | Correlación con el dron |
|---|---|---|---|---|
| 116/119 (B4 fase) | 1.5 (0.9–2.0, n=2) | 0.10 (0.06–0.14) | 0.08 | −0.11 |
| rt 23nov (120–136) | 3.4 (1.8–4.1, n=23) | 0.32 (0.20–0.45) | 0.18 (0.11–0.20) | −0.09 (−0.36 a 0.30) |
| rt ajuste23 (137–146) | 3.6 (2.6–5.0, n=8) | 0.34 (0.29–0.39) | 0.21 (0.16–0.22) | −0.01 |
| B4 Gazebo, zz 0.2 / 0.3 Hz (25 cm) | 8.5 / 8.8 | 0.200 / 0.303 | — | — |

Lectura: desde 120 la plataforma oscila con semiperiodos de 1–2.5 s, compatibles con `azar` (0.2–0.5 Hz), y con una
desviación de 3.4 cm. Una senoide de carrera C tiene desviación C/(2√2), así que C ≈ 9.6 cm; el código dice 77 mm, y la
diferencia es del orden del ruido de la medición. La correlación baja indica que no es el movimiento del dron colado
en la medición. El ANALISIS de 133–136 suponía "pad ≤ 0.05 m/s, así que vU ≈ v_rel", y eso no se cumple:
la v_rel se recalculó con la vz del pad medida (§4.6).

---

## 4. Vuelo frente a simulación, métrica por métrica

Simulación = B4 en Gazebo, condición zz (Z + zigzag, todas las perturbaciones), procesada con la misma receta.
Herramientas: `tools/comparar_vuelo_sim.py` (4.1–4.4) y `tools/analizar_vuelos_reales.py` (4.5–4.7).

### 4.1 Respuesta de actitud (comando → actitud, ajuste en lazo cerrado)

| Métrica | 116/119 | rt 23nov (120–132) | rt 23nov (133–136) | rt ajuste23 | B4 Gazebo | Origen de la diferencia |
|---|---|---|---|---|---|---|
| Retardo T [s] | 0.09 | 0.11 (0.09–0.14) | 0.12 (0.10–0.13) | 0.15 (0.13–0.15) | 0.14 (0.12–0.15) | — (coincide) |
| τ [s] | 0.27 | 0.20 (0.15–0.30) | 0.22 (0.17–0.27) | 0.13 (0.12–0.18) | 0.24 (0.18–0.33) | — |
| K | 1.80 | 1.46 | 1.53 | 1.22 | 1.40 | — |
| Margen de fase (receta) | 22.4° | 30.1° | 26.5° | 36.6° | 24.8° (31.4° sin perturbación) | — |

Con la misma receta, la planta del vuelo no es más lenta que la simulada. El modelo de actitud de Gazebo
(Ixx 0.015, motor 0.04 s) se confirma con 36 intentos más. No hay escalones de actitud en hover, así que el margen
absoluto sigue siendo el del modelo (32.5°).

### 4.2 Respuesta vertical (vcU mandada → vU del EKF; retardo + 1er orden + K, ventanas de 4 s)

| Métrica | Vuelo fase (116/119) | Vuelo rt 23nov | Vuelo rt ajuste23 | B4 Gazebo zz | Prueba offline por defecto | Offline "resc" (Francisco) |
|---|---|---|---|---|---|---|
| Retardo T [s] | 0.32 | **0.31 (0.26–0.36, n=23)** | 0.29 (0.21–0.36, n=8) | **0.23 (0.17–0.28, n=56)** | (`--kv-z`/`--tau-z` por defecto) | 0.4 |
| τ [s] | 0.25 | 0.35 (0.26–0.50) | 0.30 (0.24–0.35) | 0.30 (0.25–0.35) | | 0.4 |
| K | 1.06 | 1.23 (1.07–1.46) | 1.29 (1.17–1.40) | 1.10 (1.02–1.20) | | escala vz 1.12 |

**Origen: modelo de Gazebo/SITL.** El dron real responde en vertical ~0.08 s más tarde que el simulado, y con la capa
rt la ganancia aparente es ~12 % mayor. En la simulación, el modelo vertical (empuje → tasa de ascenso de ArduPilot,
retardo de motor 0.04 s) no se ajustó a una medición vertical. Ahora existe esa medición: 33 intentos. La prueba
offline tiene sus propios parámetros (`--kv-z`, `--tau-z`, `--retardo-z-extra`); Francisco la ajustó a "0.4 s + 0.4 s".
Esa estimación es más lenta que esta receta, con la que se medirá también la offline en la Fase 2.

### 4.3 Perturbación horizontal (lo que compensó el control, con el pad a la vista)

| Métrica | 116/119 | rt 120–132 | rt 133–136 | rt 137–146 | B4 con perturbación | B4 sin perturbación | Modelo inyectado |
|---|---|---|---|---|---|---|---|
| Sesgo por eje [m/s²] | 0.032 | 0.054 | 0.063 | 0.062 | 0.072 | 0.012 | 0.064 |
| Desviación por eje [m/s²] | 0.073 | 0.088 | 0.097 | 0.208 | 0.246 | 0.191 | 0.10 |
| Correlación (1/e) [s] | 1.3 | 0.20 | 0.21 | 0.18 | 0.16 | 0.16 | 1.0 |
| e_xy mediano en la alineación [cm] | 16.6 | 16.6 | 12.6 | 13.9 | 14.1 | 9.3 | — |

**Origen: modelo de realismo (`--perturbacion-f450`).** El sesgo medido (0.03–0.06) confirma el del modelo (0.064).
Lo aleatorio en vuelo, que incluye el ruido del estimador, es de 0.07–0.10 m/s² en 3 de 4 grupos: **menor que la
simulación incluso sin perturbación inyectada** (0.19). El 0.10 m/s² con correlación de 1 s se ajustó al vuelo del
12 nov con un controlador de 15° de margen (README 14.4), y con este dato resulta pesimista. B4 atribuía a esta
perturbación la mayor parte de sus fallas (93 % sin ella, 47 % con ella). El grupo 137–146 (0.21) es la excepción;
coincide con el zigzag nuevo de giros en su eje, que entra en la métrica como aceleración de la plataforma.
Pese a todo, el e_xy en la alineación es similar al de B4 (13–17 cm frente a 14 cm).

### 4.4 Detección del pad y latencias

| Métrica | Vuelo (120–146) | B4 Gazebo | Modelo | Origen |
|---|---|---|---|---|
| Huecos > 0.25 s por minuto | 0.0–4.1 (por grupo) | 19.9 (11.8–25.0) | `--perdida-f450`: 5 % en ráfagas de 2.2 cuadros | **modelo de realismo, pesimista** |
| Hueco máximo [s] | 0.24–0.40 | 0.52 (0.30–0.89) | — | ídem |
| Cuadros con pose nueva en el lazo [Hz] | 37 (26–43) | 30 (26–35) | ≥ 20 (criterio) | cámara real a 60 Hz con anillo frente a la de Gazebo |
| Fracción ID1 / ID2 / anillo | 0.75 / 0.16 / 0.09 | 0.86 / 0.14 / — | — | código (detector con anillo) |
| Salto de h_cam al cambiar de marcador, p90 [cm] | 4.5 (1.4–9.9) | 4.7 (3.7–5.5) | — | — (coincide; en vuelo, colas de hasta 9 cm) |
| Edad de la imagen al procesarla, p95 [ms] | 20–24 | 21 | — | — |
| Latencia de la cámara, mediana / p95 [ms] | 8 / 14 | — | — | solo en el dron |
| Edad de la telemetría de altura, p95 [ms] | **16** (14–24) | **171** (138–188) | `--retraso-f450`: p95 ~170, máx. 300 | **modelo de realismo, pesimista** |
| Edad de la telemetría de altura, máx. [ms] | 122 (20–250) | 302 | 300 | ídem |

Nota sobre la herramienta: `comparar_vuelo_sim.py` calcula "detecciones / imágenes" con los contadores ID1 + ID2
de la consola, que no cuentan el anillo, y en el vuelo da 36 %, una cifra falsa. Aquí se usa la tasa de pose
nueva del CSV. Se corrige en la Fase 2 (infraestructura).

`--retraso-f450` salió de una medición de MAVProxy por UART del 9 nov. En los vuelos del 23–24 nov la telemetría
llega 10 veces más fresca (p95 de 16 ms). El modelo de pérdida salió de los vuelos del 10–11 nov sin anillo. Los dos
deben recalibrarse con estos datos (Fase 2).

### 4.5 Fallas operativas (vuelo) frente a B4

| Desenlace | Vuelo rt (36 intentos, 120–146) | B4 principal (60) |
|---|---|---|
| Aterrizó | 25 | 43 |
| Pad perdido → devuelto | 2 | 15 |
| Tiempo agotado (90 s) | 0 | 16 |
| Cancelado al activar (pad cerca del borde de la imagen) | 3 | — (la campaña reintenta el centrado) |
| Cancelado por el piloto en vuelo | 1 (29.7 s, 4 abortos laterales) | — |
| La Pi se apagó en vuelo | 5 | — |
| Abortos por aterrizaje | 1.4 (rt 23nov), 2.0 (ajuste23) | 3.4–5.0 |

Abortos en vuelo (`ANALISIS` 133–136, 25 en total): 13 por error de altura de ±25 cm (oscilación vertical, §4.2),
8 por e_xy de 12–16 cm, 3 en el compromiso (e_xy > 7 cm) y 1 por falta de ventana X-Y. En B4 casi todos eran
laterales.

### 4.6 Contacto

| Métrica (aterrizajes) | Fase 116/119 | rt 23nov | rt ajuste23 | B4 Gazebo zz (misma receta) | B4 verdad de Gazebo |
|---|---|---|---|---|---|
| e_xy al tocar [cm] (estimado por el script) | 4.4 / 7.4 | 4.1 (1.2–13.2; uno de 207 falso\*) | 3.9 (1.3–7.3) | 8.3 (2.3–13.5) | B4: 7.5 / 5.2 / 7.8 (mediana por f) |
| vU del EKF al tocar [m/s] | −0.37 / −0.19 | −0.34 (−0.64 a −0.17) | −0.30 (−0.40 a −0.19) | −0.29 (−0.47 a −0.01) | — |
| vz del pad al tocar, medida [m/s] | — | 0.00 (−0.12 a 0.04) | −0.05 (−0.15 a −0.01) | 0.06 | 0.06 |
| **v_rel al tocar = vU − vz_pad** [m/s] | — | **−0.41 (−0.52 a −0.26, n=14)** | **−0.27 (−0.35 a −0.20, n=2)** | −0.35 (−0.43 a −0.15) | −0.33 (−0.40 a −0.11) |
| \|v_rel\| > 0.35 m/s (objetivo del equipo; vU si no hay vz del pad) | — | 9/20 | 1/5 | — | — |
| Éxito (≤ 10 cm, ≤ 0.6 m/s, ≤ 90 s) / intentos válidos | 2/2 | **18/21 (65–95 %)** | **5/7 (36–92 %)** | — | **28/60 (35–59 %)** |

\* 121509: contacto declarado 3.1 s tarde. El Kalman sin mediciones llevó el e_xy estimado a 2 m; según Francisco, el
real fue de ~9 cm. El punto 8 corrigió esto y se activó una vez en 137–146.
Intentos válidos = aterrizó + devuelto + cancelado por el piloto, sin contar los cancelados al activar ni los
apagones de la Pi.

**Origen:**
- **Código:** con la capa del 23 nov, el toque es rápido. La predicción a 35 cm corta tarde y la vU va 0.3 s detrás
  (§4.2). Con el ajuste del 23 nov, 1 de 5 toques pasa de 0.35 m/s, frente a 9 de 20 antes (n pequeño).
- **Modelo de Gazebo:** el retardo vertical menor hace que la simulación subestime este efecto.
- **Prueba:** e_xy menor en vuelo, por la plataforma más suave en X-Y.

### 4.7 Tiempo de aterrizaje

| | Vuelo rt 23nov | Vuelo rt ajuste23 | B4 principal |
|---|---|---|---|
| t hasta tocar [s] | 13.9 (4.1–56.5) | 20.7 (7.0–43.2) | 21.6–36.5 (mediana por f) |

---

## 5. Atribución de cada diferencia

| Diferencia | Origen | Qué se hace (Fase 2 o 3) |
|---|---|---|
| Plataforma: azar 0.2–0.5 Hz, carrera de ~8–10 cm, zigzag ida y vuelta con giros (desde 120); 0.10–0.15 Hz en 116/119 | prueba (e) | perfil `azar` y zigzag medido en `oscilar_plataforma.py` y en la prueba offline |
| Retardo vertical de 0.30 s (Gazebo 0.23 s), K 1.23 (Gazebo 1.10) | modelo de Gazebo/SITL | recalibrar la respuesta vertical (retardo de empuje en Gazebo; `--retardo-z-extra` / `--kv-z` / `--tau-z` en la offline) y verificar con esta receta |
| Perturbación horizontal aleatoria menor que la inyectada | modelo de realismo (`--perturbacion-f450`) | recalibrar magnitud y correlación con los vuelos (sesgo 0.06 sin cambio) |
| Telemetría p95 de 16 ms (modelo 170 ms) | modelo de realismo (`--retraso-f450`) | recalibrar con la distribución medida en vuelo |
| Huecos de detección 0–4/min (modelo ~20/min) | modelo de realismo (`--perdida-f450`); en parte el anillo | recalibrar con las secuencias de detección del vuelo (con anillo) |
| Pad con anillo; Gazebo todavía con `pad_anidado.png` | hardware (c) | textura `pad_anillo.png` en Gazebo y detector con anillo en `campana_gazebo.py` |
| Toque rápido (\|v_rel\| mediana de 0.41 m/s con rt 23nov), oscilación vertical y abortos por altura | código + modelo vertical | Fase 3 (lazo vertical, ventana más baja, h_ref acotada) |
| Contacto no detectado con el dron posado | código (ya corregido con el punto 8) | verificar en Gazebo |
| Pad perdido / deriva lateral: 2 de 36 en vuelo contra 15 de 60 en B4 | sobre todo la perturbación y la pérdida pesimistas de la simulación | se revisa después de recalibrar; Fase 3 si persiste |
| Apagones de la Pi (5 de 36) | hardware (alimentación) | no se simula; BEC dedicado (equipo) |
| `comparar_vuelo_sim.py` no cuenta el anillo en "detecciones / imágenes" | herramienta | corregir |
| Éxito de vuelo 86 % contra 47 % de B4 | suma de lo anterior | la Fase 2 debe reproducir el vuelo antes de seguir |

---

## 6. Cómo reproducir

```bash
cd ~/dron_f450
V="vuelos_20261123_sesion116_119/dron_real/logs_real vuelos_20261123_sesion120_132/dron_real \
   vuelos_20261124_sesion133_136/dron_real vuelos_20261124_sesion137_147/dron_real"
python3 -I simulacion/tools/analizar_vuelos_reales.py vuelo $V --csv vuelos.csv        # §1, 3, 4.2, 4.4–4.6
cd ~/dron_f450_sim && /usr/bin/python3 ~/dron_f450/simulacion/tools/analizar_vuelos_reales.py sim \
   logs/B4/zz_0.1 logs/B4/zz_0.2 logs/B4/zz_0.3 --csv b4_zz.csv                           # columna de B4
cd ~/dron_f450/simulacion
/usr/bin/python3 tools/comparar_vuelo_sim.py vuelo ../vuelos_20261124_sesion133_136/dron_real --condicion zz \
   --salida informe_133_136.md                                                           # §4.1, 4.3, 4.4 (por grupo)
```
Grupos para `comparar_vuelo_sim.py`: `vuelos_20261123_sesion116_119/dron_real/logs_real` (`--condicion z`),
`vuelos_20261123_sesion120_132/dron_real`, `vuelos_20261124_sesion133_136/dron_real` y
`vuelos_20261124_sesion137_147/dron_real` (`--condicion zz`). La referencia de B4 es
`paquete_pi/analisis/referencia_simulacion.json`.
