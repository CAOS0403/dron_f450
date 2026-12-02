# Campaña B5 en Gazebo + SITL (25 nov 2026)

**Versión del control:** la que voló el 24 nov (`github/main` 9e3913e: `aterrizaje_pd_ff.py` + capa de tiempo real
+ detector con anillo), lanzada con `scripts/aterrizaje_sim_f450.py --tiempo-real`. **Realismo:** B5, recalibrado con
los vuelos (`recalibracion_b5.md`). Todas las perturbaciones activas, `--fuente-z vz` y **sin la frecuencia en el
control**. Lanzador: `tools/campana_b5.sh` (reanudable); logs en `logs/B5/`. Paquete: `dron_paper_B5/`
(`tools/paquete_b5.py`).
**Éxito:** aterrizó, e_xy real ≤ 10 cm, |v_rel| real ≤ 0.6 m/s, t ≤ 90 s, pose ≥ 20 Hz. IC de Wilson al 95 %.

| Condición | Éxito | IC95 | e_xy med / máx [cm] | \|v_rel\| med / máx [m/s] | \|v_rel\| > 0.35 | t med [s] | Abortos por corrida | Fallas |
|---|---|---|---|---|---|---|---|---|
| Seno 25 cm + zigzag, 0.1 Hz | 19/20 | 76–99 % | 5.0 / 10.9 | 0.24 / 0.32 | 0 | 11.1 | 1.4 | e_xy 1 |
| Seno 25 cm + zigzag, 0.2 Hz | 15/20 | 53–89 % | 5.2 / 14.2 | 0.26 / 0.37 | 4 | 10.1 | 0.8 | e_xy 5 |
| Seno 25 cm + zigzag, 0.3 Hz | 18/20 | 70–97 % | 5.9 / 11.8 | 0.31 / 0.50 | 5 | 15.9 | 2.5 | e_xy 2 |
| **Principal** | **52/60 (87 %)** | **76–93 %** | | | 9 | | 1.5 | |
| Como en vuelo: azar 0.2–0.5 Hz, 15 cm + zigzag | 17/20 | 64–95 % | 6.2 / 13.4 | 0.26 / 0.57 | 7 | 10.0 | 1.5 | e_xy 3 |
| Original: 0.126 Hz ±5 cm + zigzag | 7/10 | 40–89 % | 5.4 / 12.3 | 0.23 / 0.28 | 0 | 10.8 | 1.2 | e_xy 3 |
| **Todo lo que cuenta** | **76/90 (84 %)** | **76–91 %** | | | 16 | | | |
| *Brazo m1 (`--rt-t-prev 0.5`, experimental), pareado con "como en vuelo"* | *19/20* | *76–99 %* | *4.5 / 10.2* | *0.26 / 0.44* | *5* | *10.8* | *1.5* | *e_xy 1* |

**Fallas y causa probable.** Los 110 intentos aterrizaron: no hubo relevos (pad perdido) ni tiempos agotados, y
ninguno pasó de 0.6 m/s. Las 14 fallas que cuentan son toques a 10.2–14.2 cm del centro. Causa probable: la deriva
lateral en el compromiso, que en los últimos ~20 cm es en parte a ciegas. El lazo X-Y, limitado a ωn 1.0 por el
margen de fase de 30°, no la corrige en ~1.5 s, y la integral se congela en el compromiso (mismo mecanismo que las
fallas de la línea base offline, `fase3_mejoras_b5.md`).
Abortos (90 corridas): por error de altura 59, en el compromiso 34, laterales 26, sin ventana X-Y 14. Los de
altura dominan, igual que en vuelo.

**B4 → B5 con la misma plataforma: 28/60 (35–59 %) → 52/60 (76–93 %).** Cambiaron a la vez el código (capa de
tiempo real y pad con anillo) y los modelos de realismo (B4 era pesimista en retención de telemetría, huecos de
detección y perturbación), así que la tabla no separa los dos efectos. **B5 "como en vuelo" contra el vuelo:** 85 %
frente a 86 % (vuelos 121–136, 18/21) y 71 % (137–146, 5/7). Comparación completa: `dron_paper_B5/RESULTADOS_B5.md`,
sección 3.

**Brazo m1:** 19 frente a 17 de 20 (McNemar p = 0.63); quita los toques de más de 0.5 m/s (0 frente a 2), pero su
efecto sobre la mediana no es consistente con la prueba previa. No se adopta.

**Limitaciones:** zigzag sin medir en el carro real (se usa el de B4); escala por marcador estimada, no medida;
masa provisional; sin efecto suelo; carrera de 15 cm en "como en vuelo" por decisión (en vuelo se midieron ~10 cm).
