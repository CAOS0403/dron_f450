# Campaña final B4 en Gazebo + SITL (17 nov 2026)

**Versión del control:** rama `union-xy`, commit `8e29577` (estimador vertical `auto` con la frecuencia medida en
línea, sincronía por fase con ventana de ±60°, `--r-xy-escala 2`; README sección 14).
**Condiciones (CLAUDE.md, reglas de realismo):** modelo F450 en Gazebo (`plataforma_f450.sdf`) con la cámara real
(calibración y distorsión de `real/calib.json`, arriba de la imagen = cola), SITL ArduCopter 4.7.1 con
`sitl/f450_sitl.parm` (verificado antes de cada sesión: `MOT_PWM_MIN/MAX` 1017/2021, `ATC_RAT_YAW_P/I` 0.18/0.018,
`MOT_THST_HOVER`), salida actitud (GUIDED_NOGPS), `--fuente-z vz --ruido-f450 --retraso-f450 --perdida-f450
--perturbacion-f450`, **sin la frecuencia de la plataforma en el control**, activación por el "piloto" con el pad
centrado (`tools/campana_gazebo.py`), devolución del control al perder el pad. Carrera vertical 25 cm; zigzag por
defecto (1.60 × 0.90 m a 0.10 m/s). Lanzador: `tools/campana_b4.sh`; logs en `logs/B4/` y
`logs/B4_diag_sin_perturbacion/`.
**Éxito:** aterrizó, e_xy real ≤ 10 cm, |v_rel| real ≤ 0.6 m/s, t ≤ 90 s, pose ≥ 20 Hz. IC de Wilson al 95 %.

## Resultados por condición

| Condición | f | Éxito | IC95 | e_xy med / máx [cm] | \|v_rel\| med / máx [m/s] | RMS altura med [cm] | t med [s] | Abortos (por corrida) | Fallas |
|---|---|---|---|---|---|---|---|---|---|
| **Principal: Z + zigzag** | 0.1 Hz | 8/20 (40 %) | 22–61 % | 7.5 / 9.5 | 0.35 / 0.51 | 3.8 | 36.5 | 99 (5.0) | tiempo 9, devuelto 3 |
| | 0.2 Hz | 12/20 (60 %) | 39–78 % | 5.2 / 8.8 | 0.34 / 0.45 | 4.3 | 21.6 | 68 (3.4) | devuelto 4, tiempo 4 |
| | 0.3 Hz | 8/20 (40 %) | 22–61 % | 7.8 / 13.0 | 0.23 / 0.38 | 8.4 | 35.9 | 67 (3.4) | devuelto 8, tiempo 3, e_xy 1 |
| | **total** | **28/60 (47 %)** | **35–59 %** | | | | | | |
| **Referencia: Z sola** | 0.1 Hz | 6/10 (60 %) | 31–83 % | 6.7 / 9.1 | 0.36 / 0.37 | 2.5 | 46.9 | 31 (3.1) | devuelto 3, tiempo 1 |
| | 0.2 Hz | 3/10 (30 %) | 11–60 % | 3.7 / 3.8 | 0.33 / 0.41 | 4.0 | 24.5 | 32 (3.2) | devuelto 4, tiempo 3 |
| | 0.3 Hz | 5/10 (50 %) | 24–76 % | 7.0 / 9.1 | 0.21 / 0.34 | 8.8 | 14.6 | 29 (2.9) | devuelto 3, tiempo 2 |
| | **total** | **14/30 (47 %)** | **30–64 %** | | | | | | |
| *Diagnóstico sin `--perturbacion-f450` (no cuenta): Z + zigzag* | 0.1 Hz | 9/10 (90 %) | 60–98 % | 4.1 / 7.2 | 0.34 / 0.36 | 2.3 | 20.4 | 12 (1.2) | devuelto 1 |
| | 0.2 Hz | 9/10 (90 %) | 60–98 % | 1.2 / 5.0 | 0.31 / 0.42 | 3.5 | 18.7 | 9 (0.9) | devuelto 1 |
| | 0.3 Hz | 10/10 (100 %) | 72–100 % | 2.4 / 6.5 | 0.26 / 0.41 | 8.9 | 12.4 | 12 (1.2) | — |
| | *total* | *28/30 (93 %)* | *79–98 %* | | | | | | |

e_xy, |v_rel|, RMS de altura y tiempo: de los aterrizajes (no solo de los exitosos). La pose fue ≥ 20 Hz en todos los
aterrizajes; las corridas con menos de 20 Hz de detección (mínimo 13 Hz) fueron las de pad perdido.

**Lo que se cumple:** cuando el dron completa el aterrizaje, cumple con margen: 42 de 43 aterrizajes con
perturbación tocaron a ≤ 9.5 cm (uno a 13.0 cm), |v_rel| ≤ 0.51 m/s, todos en ≤ 90 s. La altura sigue a la
plataforma sin conocer su frecuencia (RMS 2.5–8.8 cm). **Lo que no se cumple:** la tasa de éxito (47 %).

## Fallas y su causa

1. **Tiempo agotado (22 de 90) y pad perdido → control devuelto al piloto (25 de 90), por la deriva lateral.**
   Con la perturbación horizontal medida del F450 (sesgo 0.064 m/s² + 0.10 m/s² aleatorios con 1 s de
   correlación), el dron deriva ±10–25 cm. De los 315 abortos de B4, 232 fueron por error lateral en el
   descenso, 59 por no lograr la ventana X-Y a 0.40 m y 16 por error lateral al empezar el compromiso; solo 6
   por altura y 2 por detección. Los 25 pad perdido ocurrieron en la alineación (todos), a 0.48–1.27 m
   (mediana 0.82 m): el pad sale por el lado corto de la imagen del F450 (41°); error lateral real en la última detección de 8–38 cm (mediana 22 cm; 23 de las 25 corridas tienen ese dato).
   **Causa probable: la perturbación contra un lazo horizontal limitado a ωn 1.0** (margen de fase 32.5° con la
   planta medida; ωn 1.1 bajaría de 30°). El error de esa combinación es del orden de a/ωn² ≈ 10 cm.
   **Evidencia:** sin la perturbación, las mismas condiciones dan 28/30 con e_xy mediano 1.2–4.1 cm y la cuarta
   parte de abortos.
2. **Un toque a 13.0 cm** (zigzag 0.3 Hz): el error creció dentro de los últimos 20 cm del compromiso, que es a
   ciegas por diseño.
3. **Intentos que no llegaron a correr** (no cuentan; el lanzador los repitió): 23 veces SITL no dejó armar
   después del intento anterior (`Arm: Leaning`: el dron quedó inclinado o fuera de la plataforma tras desarmar
   sobre ella en movimiento) y 11 veces el piloto automático no logró centrarlo.

**Diferencias por frecuencia:** con zigzag, 0.2 Hz fue la mejor (60 %); 0.1 Hz agota el tiempo (la sincronía
espera un periodo de 10 s y los abortos la reinician) y 0.3 Hz pierde más el pad. Con 10–20 corridas por celda
las diferencias entre celdas no son significativas (los IC se traslapan).

## Limitaciones del modelo
- **La perturbación horizontal no se midió directamente**: se ajustó con un modelo lineal al hover del 12 nov
  con Kp 2.0 / Kd 1.5. Ese controlador tiene 15° de margen con la planta medida y aun así voló estable, lo que
  sugiere que planta y perturbación son pesimistas. Con la planta de Gazebo (prueba de escalones del 17 nov:
  retardo 0.13 s, τ 0.13 s, ganancia 1.0, contra τ 0.20 s y ×1.2 en el F450), ωn 1.2–1.4 tendría 30–36° de
  margen. **Mediciones pedidas** (`real/CAMBIOS_PARA_CARLOS.md`): escalones de actitud en hover y un hover de
  60 s con `aterrizaje_real.py` observando.
- **Sin efecto suelo, sin contacto real de las patas, sin caída de empuje con la batería; masa provisional
  (1.10 kg).** El toque y el desarme sobre la plataforma en movimiento no son realistas (de ahí `Arm: Leaning`).
- **Vibración de la cámara sin medir.** La prueba offline necesita `--vibracion 0.6` para parecerse a Gazebo y
  aun así es optimista (28–30/36 contra 5–6/18 en la verificación con 3 por condición).
- **El piloto es automático:** centra con la verdad de Gazebo a ≤ 8 cm y activa al instante; uno humano activará
  con más error y más tarde.
- **Plataforma:** senoide pura en Z y el zigzag por defecto; la plataforma real puede tener vibración y
  holguras.
