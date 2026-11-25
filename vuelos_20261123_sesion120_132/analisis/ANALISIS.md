# Vuelos del 23 nov 2026 (tarde): sesiones 121–132, control `dron_real` con `--tiempo-real` y anillo

Bajados por `ssh pi-v6`. La hora de la Pi no es real y, como la Pi se reinició varias veces, los nombres
`*_1023_HHMMSS` de distintos encendidos se mezclan. Las sesiones del grabador se ligaron a cada vuelo con la hora falsa de arranque + t_mono.

| CSV | Sesión | Resultado | t | Abortos | Espera de sincronía | v_rel prevista → al contacto (est.) | e_xy al contacto |
|---|---|---|---|---|---|---|---|
| 110733 | 125 | aterrizó | 8.9 s | 0 | 0.4 s | −0.27 → **−0.24** | 3.8 cm |
| 110941 | 126 | aterrizó | 6.4 s | 0 | 0.0 s | −0.17 → **−0.42** | 13.3 cm |
| 111144 | 125 | aterrizó | 20.4 s | 2 | 0.0 s | −0.20 → **−0.23** | 9.7 cm |
| 112608 | 128 | aterrizó | 8.2 s | 0 | 1.7 s | −0.35 → **−0.53** | 2.8 cm |
| 112930 | 128 | aterrizó | 29.9 s | 3 | 1.1 s | −0.24 → **−0.27** | 3.9 cm |
| 110903 | 127 | **la Pi se apagó en vuelo** (1.4 m, 3.6 s después de activar) | – | – | – | – | – |

Gráfica: `vuelos_tiempo_real.png` (h_est, h_ref, h_cam, vU del dron y vcU mandada).

## Lo que mejoró respecto a las sesiones 116/119
- 5 de 5 aterrizajes. La sincronía en tiempo real sí actúa: espera de 0–1.7 s (antes 16.6 s y siempre por el respaldo "sin sincronía en 15 s").
- Tiempo de aterrizaje 6–30 s (antes 21–42 s). Detección 23–30 Hz, latencia de cámara ~10 ms.

## Problemas
1. **v_rel al contacto pasa el límite de 0.35 m/s en 2 de 5** (−0.42 y −0.53). La predicción se hace a ~35 cm; en los últimos 0.2–0.3 s el dron
   acelera hacia abajo y el limitador (`rt_cod = v_rel`) entra tarde.
   - 112608: al cambiar de ID1 a ID2 a 14 cm, h_est salta ~3–5 cm y vU pasa de −0.27 a −0.45 m/s en un ciclo.
   - 110941: el dron se quedó a ~15 cm y h_ref siguió bajando hasta −0.10 m; el error acumulado lo hizo caer a −0.45 m/s. h_ref debería
     detenerse (o no bajar del suelo) si el dron no lo sigue.
2. **El lazo de altura oscila** (periodo ~2–2.5 s, la vU va ~0.3–0.4 s detrás de la vcU). Causa los 5 abortos por error de altura o por e_xy.
   - 112930, t = 6.0–6.6 s: bajaba a −0.85 m/s (vcU −0.75 a 0.6 m de altura); tras el aborto h_est llegó a **3 cm** antes de que el empuje
     máximo lo frenara. Casi toca el pad en pleno aborto.
   - 111144: sube a +0.45 m/s con vcU −0.6 → aborto por +25 cm.
   Conviene bajar la ganancia vertical o limitar la velocidad de descenso (p. ej. ≤0.4 m/s por debajo de 0.8 m).
3. **Cambios de marcador** (ID1↔ID2↔anillo): en 5 vuelos hubo 29 cambios ID1↔ID2, con saltos de h_cam de hasta 6.5–8.7 cm (p90).
   Entre 0.35 y 0.6 m se usa el ID2 el 36 % del tiempo, porque el ID2 anidado impide leer el ID1.
   La diferencia de ~6 cm entre h_cam y h_est NO es un error: es la altura del lente con el dron posado (alt_lente_posado_m 0.057).
   Con solo el anillo (IDs 13–17) cerca del suelo, el e_xy llegó a 12–13 cm (110941).
4. **Alimentación de la Pi: sigue igual de mal.**
   - Sesión 127: la Pi se apagó en GUIDED_NOGPS armado a 1.4 m (batería 10.6 V, 10–13 A). Aquella vez GUID_TIMEOUT era 3 s.
   - La sesión 126 termina justo al desarmar después del aterrizaje (otro reinicio).
   - `throttled=0x50000` en 121, 128, 129, 130 y 131; 129–131 duraron 1–52 s (reinicios seguidos en banco); en la 128 hubo dos pérdidas del enlace UDP antes de armar.
   - La batería baja a 9.6–10.0 V bajo carga (sesiones 125 y 128).
   La consola muestra `GUID_TIMEOUT 1.0` desde 112243 y `FS_GCS_ENABLE 0`.

## Siguientes pasos sugeridos
1. BEC dedicado de ≥5 A para la Pi 5 antes de volar más.
2. Amortiguar el lazo vertical, limitar la descent rate y no dejar que h_ref baje de 0 ni se despegue más de ~10 cm de h_est.
3. Rehacer la ventana de contacto lo más cerca posible del suelo (≤15 cm) o usar la vU del EKF directamente; suavizar los saltos de h_est al cambiar de ID.
4. Para confirmar qué pasó en la sesión 127 tras el apagón, bajar el .bin de la Pixhawk de ese vuelo (no se bajó; ~40 s/MB).

## Cambios hechos después de este análisis (23 nov, noche). NO están en la Pi
- `dron_real_prueba/pi/scripts/aterrizaje_tiempo_real.py` (solo afecta a `--tiempo-real`):
  - feedforward de la vz del pad 0.5, acotada a ±0.15 m/s;
  - P de altura 0.8 1/s (antes 1.22);
  - límite de acercamiento aplicado al comando: |v_rel| ≤ clip(h/0.8, 0.25, 0.45) m/s;
  - retardo y constante de la predicción: 0.34 s y 0.30 s.
  - Para volver a como estaba: `--rt-k-ff-vel 1 --rt-v-ff-max 0 --rt-kpos-z 0 --rt-v-bajada-max 0 --rt-retardo-z 0.3 --rt-tau-z 0.5`.
- `dron_real_prueba/pi/real/detector_anillo.py`:
  - pose combinada con 2 o más marcadores (también solo ID1 + ID2);
  - lados medidos (ID2 de 19.44 mm);
  - corrección de escala cuando solo se ve el ID2.
  - La autoprueba pasa: error del ID2 solo de 2.9 → 1.9 mm.
- Simulador (`simulacion/tools/prueba_offline.py`): opciones nuevas `--retardo-z-extra`, `--escala-vz` y `--retardo-cam-extra`, con valores por defecto que no cambian nada.
  - Con `--kv-z 3.3 --tau-z 0.05 --escala-vz 1.12 --retardo-cam-extra 0.08` reproduce la respuesta vertical (0.3–0.4 s + 0.4 s) y el falso movimiento del pad (0.06 m/s) que se vieron en los vuelos.
- Prueba A/B en ese mundo, que **quedó incompleta** porque se detuvo:
  - viejo: 1/12 aterrizajes en lab y 1/12 en irreg (34 y 14 abortos);
  - nuevo: 2/5 en lab (12 abortos).
  - Ese mundo resultó más duro que la realidad (en el real fueron 5/5), así que el A/B no es concluyente. Falta repetirlo con un mundo menos pesimista antes de volar.

## Estado al cerrar (23 nov, ~23:10). Seguir mañana
- El mundo `r1cam` (con `--retardo-cam-extra 0.08`) estropeaba el XY: e_xy mediano de 15.7 cm, contra 8–10 cm en los vuelos reales. Por eso el A/B anterior no sirve.
- El mundo **`resc`** (`--kv-z 3.3 --tau-z 0.05 --escala-vz 1.12`, sin retardo de cámara) se parece al real:
  - control viejo: 4/4 aterrizajes, 8 abortos, e_xy de 4.5 cm;
  - pad estimado moviéndose en falso 0.04–0.06 m/s;
  - respuesta vertical de 0.4 s de retardo + 0.4 s.
- Pendiente: el A/B en `resc`, lab e irreg, n = 12, con el detector nuevo en ambos:
  ```
  cd analisis/ab_offline && PAR=8 python3 correr.py ab2_viejo resc 12 lab irreg -- VIEJO
  PAR=8 python3 correr.py ab2_nuevo resc 12 lab irreg
  python3 res.py ab2_viejo ab2_nuevo
  ```
  (`correr.py` escribe en `simulacion/logs_offline/ajuste_vertical/`.) Tarda unos 25 min. Después, decidir si se copia a la Pi.
- En `ab_offline/` quedaron los respaldos `*.antes*` de la capa, del detector y de `prueba_offline.py` anteriores a estos cambios.
