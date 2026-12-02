# Campaña B6 — protocolo (fijado antes de la primera corrida)

Fecha: 1 dic 2026. Rama `campana-b6` (desde `campana-b5v2`, c598e5b). Código de la campaña: el del commit que
agrega este archivo (`git log -1 -- resultados_offline/campana_B6_protocolo.md`).

**Pregunta.** La contribución del paper es la ventana de contacto (`scripts/aterrizaje_tiempo_real.py`,
`--sync-modo tiempo_real`), ya demostrada en vuelo. B6 es evidencia de respaldo, no un requisito: ¿reduce además la
velocidad relativa al tocar frente a no usarla? Cualquier resultado es válido y se reporta tal cual.

## Condición única ("como en vuelo")
- Plataforma: `--perfil azar --freq 0.2 --freq2 0.5 --amp 0.05 --semilla-plat 31 --xy zigzag`. `--amp` es la
  semiamplitud (perfil azar: `z = −A cos(2π f_k t)`), así que la carrera pico a pico es 10 cm (B5 usaba 15 cm).
  Comprobado en `osc.log`: "A = 0.050 m (carrera 0.10 m)".
- Control: el de B5 (`scripts/aterrizaje_sim_f450.py`, capa de tiempo real + anillo) con todo el realismo B5
  (`--realismo b5`, `--ruido-f450 --retraso-f450 --perdida-f450 --perturbacion-f450`, `--fuente-z vz`), sin `--freq`.
- Respuesta vertical: `--retardo-vz-extra 0` (además del retardo de 0.08 s de realismo B5; la calibración dio S = 0, ver
  `campana_B6_calibracion.md`). K de Gazebo 1.09 frente a 1.25 en vuelo: no se corrige (sección 1).

## Brazos (opciones del control tras `--` en `tools/campana_gazebo.py`)
| Brazo | Opciones | Qué quita |
|---|---|---|
| A | `--sync-modo tiempo_real --retardo-vz-extra 0` | nada (ventana completa) |
| B | A + `--rt-retardo-z 0 --rt-tau-z 0.02` | el modelo del retardo del dron en la predicción |
| C | A + `--rt-v-contacto 5 --rt-v-contacto-max 5` | la compuerta de velocidad (la ventana nunca bloquea por v_rel) |

## Semillas y orden
- Semillas de realismo 7001–7020, las mismas en los tres brazos (`campana_gazebo.py --semilla`).
- Orden intercalado A1, B1, C1, A2, …, C20 (`tools/campana_b6.sh principal`). Gazebo + SITL se relanzan cada 15
  intentos o si se caen.
- Una corrida por (brazo, semilla). Falla de entorno = el intento no deja fila en `resumen.csv` (no se pudo
  centrar, el control no arrancó, colgado): se repite con la misma semilla y se anota en `logs/B6/repeticiones.txt`.
  Un intento que corre y falla (devuelto, tiempo, abortos, toque fuera de criterio) cuenta tal cual.
- No se cambian parámetros ni se agregan corridas después de ver resultados.
- Limitación conocida: el pareo es por semilla de realismo; la fase de la plataforma al activar no se controla
  (el oscilador corre continuo), lo que agrega varianza no pareada. El intercalado reparte la deriva del entorno.

## Métricas (verdad de Gazebo)
- Éxito: aterrizó, e_xy ≤ 10 cm, |v_rel| ≤ 0.6 m/s, t ≤ 90 s y pose ≥ 20 Hz (como B5); IC de Wilson al 95 %.
- |v_rel| al tocar (`v_rel_real`): mediana, p90 y fracción > 0.35 m/s.
- e_xy al tocar, espera en h_commit (`rt_t_ventana`), abortos (total y por tipo: lateral, ventana X-Y, en el
  compromiso, altura), tiempo de aterrizaje.
- En A: `rt_v_rel_prev` del último compromiso contra `v_rel_real` (sesgo = media de prevista − real, RMS).

## Pruebas (`tools/paquete_b6.py`)
- Primaria: A vs C en |v_rel|, Wilcoxon de rangos con signo pareado, bilateral, sobre las semillas con contacto en
  ambos brazos (se reporta el número de pares). Efecto: Hodges–Lehmann de A − C con IC 95 % (inversión exacta de
  Wilcoxon) y r rank-biserial.
- Secundarias: A vs B en |v_rel| (igual); McNemar exacto en éxito para A vs C y A vs B, con la diferencia pareada de
  proporciones e IC 95 % de Newcombe.
- α = 0.05 sin corrección; Holm sobre las 4 pruebas como sensibilidad.
- Con n = 20 por brazo, "sin diferencia significativa" no significa "sin efecto": se dice así y se da el IC.

## Entrega
`campana_B6_resumen.md` (tabla por brazo, pruebas, figuras `campana_B6_vrel.png` y
`campana_B6_prevista_vs_real.png`, `campana_B6_corridas.csv`, commit exacto, párrafo en inglés para el paper según
el resultado).
