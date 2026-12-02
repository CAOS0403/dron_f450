# Fase 3 de B5: mejoras probadas (25 nov 2026)

Base: el código que voló (`github/main`, capa de tiempo real con los ajustes del 23 nov, puntos 7–9), con los modelos
de realismo B5 (`resultados_offline/recalibracion_b5.md`) y sin conocer la frecuencia. Ninguna mejora cambia
ganancias (el margen de fase sigue en 32.5° con la planta medida) ni usa la verdad de Gazebo o banderas de solo
simulación: todas actúan con las mismas entradas en el F450.
Comparación pareada: `tools/comparar_pareado.py` (mismas semillas de realismo y de plataforma; McNemar exacta para el
éxito, prueba de signo para |v_rel|). Éxito: e_xy ≤ 10 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s, con la verdad.

## Candidatas

| # | Qué hace | Problema que ataca (vuelo / B4) |
|---|---|---|
| m1 `--rt-t-prev 0.5` | límite de acercamiento con la altura prevista dentro de 0.5 s (h + v_rel·T), no con la actual | toque rápido: la vU va ~0.6 s detrás del comando y el límite entraba tarde |
| m2 `--rt-escala-marcador 1` | escala del ID 2 y del anillo aprendida en línea frente al ID 1, en cada cambio de marcador | saltos de h_cam de −5 % al pasar del ID 1 al ID 2 (vuelo) |
| m3 `--rt-exy-prev 0.06` | la ventana de contacto exige además \|e_xy + v_rel_xy·t_contacto\| ≤ 6 cm | deriva lateral en el compromiso: las 4 fallas de la base offline (e_xy de 10–12 cm, con el lazo X-Y limitado por el margen) |

## Prueba offline (mundo b5; 0.1/0.2/0.3 Hz y azar de 15 cm, Z sola y con zigzag; 6 por celda = 48 pares)

| Brazo | Éxito | Discordantes (base sí / brazo sí) | p McNemar | \|v_rel\|: brazo más lento / más rápido (p) | \|v_rel\| > 0.35 | e_xy mediana [cm] |
|---|---|---|---|---|---|---|
| base | 44/48 | — | — | — | 11 | 4.3 |
| m1 | 41/48 | 7 / 4 | 0.55 | 30 / 17 (0.08) | 7 | 4.9 |
| m2 | 42/48 | 5 / 3 | 0.73 | 24 / 24 (1.0) | 14 | 4.0 |
| m3 | **48/48** | 0 / 4 | 0.125 | 14 / 34 (**0.006**, más rápido) | 20 | 4.0 |
| m1 + m3 | 43/48 | 5 / 4 | 1.0 | 21 / 26 (0.56) | 19 | 4.5 |

m2 sí corrige la escala (salto ID1→ID2 de −5.0 % a −2.1 %), pero no cambia ni |v_rel| ni el éxito: en la
simulación los saltos de marcador no son lo que produce los toques rápidos. No pasó a Gazebo.

## Gazebo (condición "como en vuelo": azar 0.2–0.5 Hz, 15 cm, zigzag; realismo B5; semillas pareadas)

| Brazo | Pares | Éxito | \|v_rel\| mediana | > 0.35 | > 0.5 | máx. | e_xy mediana [cm] | Abortos |
|---|---|---|---|---|---|---|---|---|
| base (B5_ab + B5_ab2) | 32 | 27 | 0.26 | 11 | 7 | 0.79 | 4.8 | 39 |
| m1 (B5_ab + B5_ab2) | 32 | 28 | 0.35 | 17 | **2** | 0.64 | 6.2 | 44 |
| base (B5_ab) | 16 | 15 | 0.24 | 5 | 4 | 0.79 | 4.4 | 24 |
| m3 (B5_ab) | 16 | 12 | 0.35 | 8 | 5 | 0.65 | 4.4 | 30 |

- **m3: no se adopta.** Gazebo no confirma la mejora offline (12 frente a 15 de 16) y el toque es más rápido, en
  línea con la prueba offline (3 intentos > 0.6 m/s).
- **m1: no se adopta.** Empata en éxito (28 frente a 27). Recorta la cola de toques muy rápidos (> 0.5 m/s: 2
  frente a 7; en los 12 pares con algún |v_rel| > 0.45, m1 fue menor en 9 y mayor en 3, p = 0.15), pero sube la
  mediana de 0.26 a 0.35 y los toques > 0.35 de 11 a 17. No es una mejora clara.

**Lectura:** con la respuesta vertical del F450 (~0.3 s + 0.3 s), limitar la velocidad de bajada del dron no baja
la v_rel al tocar. Lo que la decide es la fase del pad (subiendo o bajando) cuando el dron llega. Tres intentos
(m1, m2, m3) no resolvieron la sobreamplificación vertical; queda como problema abierto para decidir con Alberto.

## Estado del código
Las tres opciones se implementaron en `scripts/aterrizaje_tiempo_real.py` (commit 76ca511) y se **revirtieron** para
que la capa siga byte a byte igual a la de la Pi. Para volver a probarlas: `git show 76ca511`.
No se agregó nada a `real/CAMBIOS_PARA_FRANCISCO.md`, porque no hubo mejoras adoptadas.
Logs: `logs_offline/tiempo_real/b5_base`, `b5_m1_tprev`, `b5_m2_escala`, `b5_m3_exyprev`, `b5_m13`;
`logs/B5_ab/`, `logs/B5_ab2/`.
