# Vuelos del 24 nov 2026: sesiones 133–136, control `dron_real` con `--tiempo-real` y anillo

Se bajaron por `ssh pi-v6`. **En la Pi seguía el código del 23 nov por la tarde.** Los sha256 de `aterrizaje_tiempo_real.py` y
`detector_anillo.py` coinciden con los respaldos `*.antes*` de `vuelos_20261123_sesion120_132/analisis/ab_offline/`. Los ajustes
de la noche del 23 (FF del pad 0.5, Kpos 0.8, límite de acercamiento al comando, detector nuevo) **no se probaron**: estos vuelos son
más datos del control viejo.

Los nombres `*_1023_HHMMSS` no sirven para ordenar, porque 133, 134 y 135 arrancaron todas con la misma hora falsa (11:58:5x).
Cada vuelo se ligó a su sesión por `t` (= t_mono del grabador).

## Intentos (21 activaciones)
| Resultado | n | CSV |
|---|---|---|
| Aterrizó | 16 | 115956 120109 120339 120516 121045 121241* (135) · 121050 121307 121509 121912 122321 122517 122809 122940 123106 123241 (136) |
| Cancelado al activar (pad al 92–101 % del borde de la imagen) | 3 | 120118 (134), 121033 (136), 121212 (135) |
| Devuelto a ALT_HOLD (pad perdido a 1.24 m) | 1 | 122510 |
| **La Pi se apagó en vuelo** | 3 | 120256 (133), la 2.ª activación de 134 (sin CSV) y 121241* (135, al tocar) |

## Métricas de los 16 contactos (`metricas.py`)
El "toque" se toma desde que la vU del EKF se queda en |vU| < 0.08 m/s hasta el final. La vU de toque es la mínima en los 0.3 s previos.
El pad real se mueve a ≤ 0.05 m/s (0.126 Hz, ±6 cm), así que **la vU del dron ≈ v_rel real**. La `plat_vU` estimada (±0.17) es error del filtro.

| CSV | Ses | t | Abortos | Espera de sincronía | vU al tocar | e_xy | Nota |
|---|---|---|---|---|---|---|---|
| 115956 | 135 | 4.0 | 0 | 0.0 | **−0.60** | 3.0 | primer vuelo: bajó directo |
| 120109 | 135 | 12.7 | 1 | 0.0 | −0.23 | 3.1 | |
| 120339 | 135 | 11.8 | 1 | 0.0 | −0.28 | 3.1 | |
| 120516 | 135 | 21.6 | 2 | 0.0 | −0.31 | 8.8 | |
| 121045 | 135 | 15.1 | 1 | 0.0 | −0.33 | 4.5 | contacto declarado **2.6 s tarde** |
| 121241 | 135 | 12.3 | 1 | 0.0 | −0.23 | 0.5 | la Pi se apagó ~0.4 s después del contacto |
| 121050 | 136 | 10.6 | 1 | 0.3 | −0.24 | 5.6 | |
| 121307 | 136 | 9.1 | 0 | 1.7 | **−0.41** | 3.7 | |
| 121509 | 136 | 13.8 | 1 | 0.0 | ≈ −0.25 | ~9 | contacto declarado **~3.1 s tarde** |
| 121912 | 136 | 10.4 | 1 | 0.3 | **−0.55** | 6.7 | |
| 122321 | 136 | 18.6 | 1 | 0.0 | −0.32 | 5.0 | |
| 122517 | 136 | 56.5 | **9** | 0.0 | −0.34 | 4.2 | 8 abortos por error de altura |
| 122809 | 136 | 20.5 | 2 | 0.0 | **−0.44** | 9.3 | |
| 122940 | 136 | 17.7 | 1 | 0.0 | **−0.64** | 1.2 | |
| 123106 | 136 | 19.7 | 2 | 0.0 | **−0.43** | 4.0 | |
| 123241 | 136 | 14.0 | 1 | 0.2 | **−0.37** | 2.6 | |

- XY bien: e_xy al tocar de 0.5 a 9.3 cm (mediana ~4 cm).
- Sincronía: espera de 0–1.7 s, casi siempre 0.
- **Velocidad de toque: 7 de 16 pasan de 0.35 m/s** (−0.37 a −0.64). Ayer fueron 2 de 5.
- 25 abortos en total:
  - 13 por error de altura de ±25 cm (8 de ellos en 122517);
  - 8 por e_xy de 12–16 cm;
  - 3 en el compromiso (e_xy de 7 cm);
  - 1 por falta de ventana X-Y.

Gráfica: `ultimos_6s.png` (h_est, h_ref, vU y vcU en los 6 s antes del contacto declarado; la línea roja marca −0.35 m/s).

## Problemas
1. **El toque sigue siendo rápido, y es el mismo mecanismo de ayer.** En el compromiso la vcU va de −0.45 a −0.6 m/s. Cuando
   la predicción corta (`v_rel`), la vU del dron sigue ~0.3–0.4 s detrás y toca a −0.5/−0.6. Se ve en:
   - 115956: vcU llega a −0.01, pero la vU es −0.60 al tocar;
   - 121912: vcU −0.04, vU −0.55;
   - 122940: vcU −0.6 hasta el suelo.

   Es justo lo que ataca el límite de acercamiento aplicado al comando (cambios del 23 por la noche, que aún no están en la Pi).
2. **Contacto no detectado cuando el dron ya está posado** (121045, 121509). Al tocar, la cámara deja de dar detecciones nuevas
   (h_cam se congela en 0.12–0.13 m). El filtro del pad ("singer") sigue extrapolando el pad hacia abajo a −0.15 m/s. Con eso:
   - h_est sube de 0.02 a 0.45 m y e_xy de 5 cm a 2 m, todo falso;
   - el control sigue mandando vcU −0.55/−0.67 durante 2.6–3.1 s;
   - el contacto sale por el respaldo con valores absurdos, que quedan así en `resumen.csv` (e_xy 176 y 209 cm).

   Hay que detectar el contacto también por la vU del EKF ≈ 0 mientras se manda bajar, y/o congelar el filtro del pad sin mediciones a h < 15 cm.
3. **La alimentación de la Pi empeoró: 3 apagones en vuelo, todos 4–14 s después de entrar en GUIDED_NOGPS.**
   - 133: arrancó con `throttled=0x50000`. Se apagó en descenso a ~0.3 m (10.5 V, 11.5 A).
   - 134: se apagó justo al reactivar a ~1 m, tras un cancelado (10.4 V, ~11 A).
   - 135: se apagó al contacto del 7.º intento (10.0 V, 10.8 A).
   - 136 aguantó 13 intentos con la batería en 9.3 V y 15.8 A: los apagones **no dependen del voltaje de la batería**.
   - La Vcc de la Pixhawk se mantuvo estable (4.74–4.86 V).

   Las tres sesiones terminan armadas en GUIDED_NOGPS. Con GUID_TIMEOUT = 1 s, el piloto recuperó el dron las tres veces (no hay daños registrados).
4. **Batería.** La sesión 136 terminó en 9.70 V en reposo (39 %), o sea ~3.23 V por celda en una 3S: descarga excesiva.
   Conviene cortar a ~10.5 V en reposo.
5. Los 3 cancelados fueron por activar con el pad cerca del borde de la imagen (lo avisa la consola).

## Siguientes pasos
1. Poner el BEC dedicado de ≥ 5 A para la Pi 5 **antes de volar otra vez**. Hoy hubo 3 apagones armados.
2. Copiar a la Pi los ajustes del 23 por la noche (límite de acercamiento, FF 0.5, Kpos 0.8, detector). Atacan el problema 1.
3. Detectar el contacto con la vU del EKF y no dejar que el filtro del pad derive sin mediciones (problema 2).
4. Para ver qué pasó tras cada apagón, bajar los .bin de la Pixhawk de las sesiones 133, 134 y 135.
