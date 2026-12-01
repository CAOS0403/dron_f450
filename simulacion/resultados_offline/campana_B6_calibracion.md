# Campaña B6 — calibración de `--retardo-vz-extra` (1 dic 2026)

Respuesta vertical comando → dron (vcU → vU del EKF): retardo T, primer orden τ y ganancia K, con
`resp_vertical()` de `tools/analizar_vuelos_reales.py` (ventanas de 4 s con el script mandando, r² > 0.5), la
misma receta en vuelo y en Gazebo. Mediana por intento y, entre intentos, mediana (p10–p90).
Herramientas: `tools/calibrar_b6.sh` (corridas) y `tools/calibrar_vertical_b6.py` (tabla).

Gazebo: condición de B6 (azar 0.2–0.5 Hz, 10 cm, zigzag, realismo B5 completo), brazo A, 6 intentos por valor
con las semillas de realismo 7900–7905 (no cuentan para B6). `--retardo-vz-extra S` se suma al retardo de 0.08 s
que ya mete `--realismo b5` (`realismo_b5.RETARDO_VERTICAL`).

| Fuente | Intentos con ajuste | T [s] | τ [s] | K | carrera del pad [cm] | |vz| p95 del pad [m/s] |
|---|---|---|---|---|---|---|
| Vuelo (capa rt, 23–24 nov) | 31 | 0.30 (0.26–0.36) | 0.33 (0.25–0.50) | 1.25 (1.08–1.46) | 16.4 (8.8–30.4) | 0.18 (0.11–0.22) |
| Gazebo B5 (15 cm, S=0) | 20 | 0.29 (0.22–0.36) | 0.35 (0.25–0.50) | 1.10 (1.00–1.20) | 17.1 (15.1–20.3) | 0.19 (0.14–0.24) |
| Gazebo S=0.00 | 6 | 0.30 (0.23–0.33) | 0.31 (0.28–0.42) | 1.09 (1.02–1.20) | 12.9 (12.1–14.9) | 0.15 (0.13–0.15) |
| Gazebo S=0.03 | 6 | 0.32 (0.15–0.36) | 0.31 (0.23–0.50) | 1.12 (1.08–1.14) | 12.6 (10.5–13.8) | 0.14 (0.12–0.15) |
| Gazebo S=0.06 | 6 | 0.34 (0.26–0.36) | 0.38 (0.28–0.50) | 1.13 (1.05–1.24) | 12.2 (10.4–14.6) | 0.15 (0.14–0.16) |

Regla (T mediana más cercana a 0.30 s, empate → el menor): **--retardo-vz-extra 0** (T 0.300 s).

## Antes y después
- **Antes** (S = 0, es decir, realismo B5 tal cual): T 0.30 s, τ 0.31 s, K 1.09. El historial de B5 (15 cm) daba
  T 0.29, τ 0.35, K 1.10.
- **Después**: la regla fijada antes de medir elige **S = 0**: B5 ya reproduce el retardo y la constante de tiempo
  del vuelo (T 0.30 / τ 0.33). Con S = 0.03 y 0.06, T sube a 0.32 y 0.34 s. B6 corre con `--retardo-vz-extra 0`,
  que es la configuración de B5.
- **K no se puede calibrar con un retardo**: Gazebo da 1.09 (1.02–1.20) y el vuelo 1.25 (1.08–1.46), unos 13 % menos.
  En vuelo el dron responde más que lo comandado; en Gazebo un poco menos. No se toca: la escala del empuje
  (WP_SPD_UP/DN) y la planta son de la sección 1 de las reglas de realismo. Es una diferencia conocida de B6 frente al
  vuelo: con K menor el dron sigue el comando más despacio, lo que favorece toques más suaves en todos los brazos.
- Carrera del pad: la verdad de Gazebo (`gt_plat_U`) da 10.0 cm de pico a pico en los 18 intentos. La estimada con
  la cámara (columna "carrera del pad") da 12–13 cm porque incluye el error de la estimación; en vuelo, esa misma
  medida da 16 cm (8.8–30.4).
