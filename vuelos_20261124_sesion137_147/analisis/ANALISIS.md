# Vuelos del 24 nov 2026 (mediodía): sesiones 137–147, `--tiempo-real` con ajustes del 23 y desarme

Etiqueta de todos los intentos: `rt ajuste23 desarme +anillo`. Es el **primer vuelo con los ajustes de la noche del 23**:
- límite de acercamiento aplicado al comando;
- FF 0.5 y Kpos 0.8;
- detector con anillo;
- detección de "posado" (punto 8);
- desarme automático (punto 9).

Las consolas confirman que el 8 y el 9 actuaron (líneas `posado:` y `quieto 0.5 s: DESARMO`).

> **Ojo con el código de la Pi.** El `aterrizaje_tiempo_real.py` copiado de la Pi al bajar los datos (`codigo_pi/`) **no tiene el punto 9**.
> Sí tiene el 8 y difiere del repo solo en ese bloque (53 líneas). Aun así, en vuelo sí desarmó. O alguien lo revirtió en la Pi después
> de volar, o el desarme se cargó desde otro archivo. **Antes del próximo vuelo hay que verificar en la Pi qué versión va a correr.**

Los vuelos se ligaron a cada sesión por `t` (= t_mono), porque las horas de la Pi son falsas.
- Scripts: `metricas.py` y `grafica.py` (los mismos que en 133–136, con el mapa nuevo) y `cola.py` (últimos 1.6 s de cada CSV).
- Gráfica: `ultimos_6s.png`.

## Sesiones (11 arranques de la Pi)
| Ses | Qué pasó |
|---|---|
| 137, 138, 139 | Vacías: la Pi arrancó con `throttled=0x50005` (**bajo voltaje en ese momento**) y se reinició sin llegar a grabar. |
| 140 | Vuelo. 2 intentos. **La Pi se apagó en vuelo** (GUIDED_NOGPS, armado, 10.3 V, 9 A). |
| 141 | Vuelo. 1 intento devuelto a ALT_HOLD. Luego `Potential Thrust Loss (3)` con 16.2 A / 9.9 V y **la Pi se apagó 1.3 s después**, armada. |
| 142 | Vuelo largo: 6 intentos, 4 aterrizajes. Terminó desarmado (cambio de batería). |
| 143 | Vuelo. 2 aterrizajes. **La Pi se apagó con el dron en el pad** (GUIDED_NOGPS, armado, 10.5 V, 5 A). |
| 144, 145, 146 | Arranques de 1 a 6 s con `0x50000`: reinicios en cadena. |
| 147 | Encendido de la descarga, sin batería de vuelo (1.3 V) y **aun así con `0x50000`**. |

## Intentos (11 activaciones)
| Resultado | n | CSV |
|---|---|---|
| Aterrizó | 6 | 124108 124252 124413 124618 (142) · 124634 124837 (143) |
| Cancelado al activar (pad al 75 % del borde, o el piloto salió) | 3 | 124058, 124612 (0 s), 124048 (29.6 s en alinear, tras 2 abortos por e_xy) |
| Devuelto (pad perdido 1.5 s a 1.18 m) | 1 | 124125 (141) |
| **Apagón de la Pi durante el intento** | 1 | 124119 (140, en alinear a ~0.45 m) |

124837 sí tocó el pad, pero el contacto no se detectó y la Pi se apagó 1.8 s después del toque. Cuenta como aterrizaje y como apagón.

## Contactos
"Toque" es el instante en que la vU del EKF cae a ~0 (salto de aU), visto a mano con `cola.py`.

| CSV | Ses | vU al tocar | e_xy al tocar | Contacto declarado | Desarme |
|---|---|---|---|---|---|
| 124108 | 142 | −0.25 | 6.1 cm | a tiempo | por el piloto (ALT_HOLD 1.9 s después) |
| 124252 | 142 | **−0.39** | 2.2 cm | a tiempo | automático |
| 124413 | 142 | −0.19 | 7.3 cm | a tiempo | automático |
| 124618 | 142 | **−0.38** | 2.7 cm | 0.22 s tarde | automático |
| 124634 | 143 | −0.23 | 5.0 cm | 0.45 s tarde, por "posado" | automático |
| 124837 | 143 | −0.27 | 13.4 cm | **nunca** | — (se apagó la Pi) |

**Mejoró mucho frente a 133–136 (código viejo):**

| | 133–136 (código viejo) | 137–147 (ajustes del 23) |
|---|---|---|
| Toques > 0.35 m/s | 7 de 16 | 2 de 6 (y apenas: 0.38 y 0.39) |
| Peor toque | 0.64 m/s | 0.39 m/s |
| Mediana | ~0.33 m/s | ~0.26 m/s |
| Abortos por error de altura | 13 | 1 |

En el compromiso, la vcU ahora ronda −0.25 m/s, no −0.5/−0.6. El lazo vertical ya no oscila.

Desarme automático: 4 de 4, siempre que el script llegó a declarar el contacto y el piloto no tomó el control antes.
En esos 4, desarmó 0.5 s después de quedar quieto, con |vz| ≤ 0.02 m/s.

Abortos (12 en total), ahora casi todos por XY:
- 9 por e_xy de 12 a 21 cm;
- 2 por falta de ventana X-Y;
- 1 por altura.

## Problemas
1. **La Pi sigue apagándose: 3 apagones con el dron armado, y además arranques en cadena.**
   - Los 3 apagones con el dron armado (140, 141 y 143) no dependen de la corriente: van de 5 A (dron en el pad) a 16 A.
   - La Vcc de la Pixhawk se mantuvo estable (4.73–4.86 V).
   - En 147, sin batería de vuelo, la Pi también arrancó con bajo voltaje: **su fuente actual no alcanza ni en banco**.
   - Dos de los 6 apagones en vuelo de estos dos días (135 y 143) fueron justo después del contacto. El golpe podría estar moviendo un
     conector de alimentación de la Pi: hipótesis, no está comprobado.
   - En total, de 133 a 143 van 6 apagones en vuelo. Con GUID_TIMEOUT = 1 s, el piloto recuperó el dron cada vez.
2. **El límite de acercamiento deja pasar ~0.40 m/s cerca del pad.**
   - El límite es `vz >= vz_pad_ff − v_acerc_max(h)`, con v_toque = 0.25.
   - Cerca del suelo, el Kalman estima el pad bajando a −0.15/−0.18 m/s (`plat_vU`). Eso es error del filtro: el pad real va a ≤ 0.05 m/s.
   - Con `--rt-v-ff-max 0.15`, el límite efectivo queda en −0.15 − 0.25 = −0.40 m/s, y así fueron 124252 y 124618 (−0.39 y −0.38).
   - Arreglo propuesto: `--rt-v-ff-max 0.05` (la velocidad real máxima del pad), o no restar la vz del pad en el límite a h < 0.2 m.
   - Nota menor: la columna `vcU` del CSV es el comando **antes** del límite (llega a −0.5). El dron sigue al límite (`rt_lim_vz = 1`).
     El "Límite de acercamiento activo: 0 ciclos" del resumen es el contador del paquete, no el de este límite.
3. **La detección de posado falló en 124837.**
   - Tocó a −0.27 m/s, h_cam se congeló en 0.176 m y el filtro hizo derivar h_est de 0.07 a 0.19 m y e_xy de 13 a 42 cm.
   - El control siguió mandando bajar (vcU hasta −0.52).
   - El posado no saltó porque el dron rebotaba en el pad: vU oscilaba entre −0.01 y +0.10, y `--rt-posado-v 0.08` reinicia la
     cuenta cada vez que |vz| ≥ 0.08.
   - En 124634 sí funcionó, con 0.45 s de retraso.
   - Arreglo propuesto: subir `--rt-posado-v` a ~0.15, o usar el promedio de vz en la ventana. Sumar como señal que h_cam deje de
     cambiar mientras se manda bajar.
4. **Batería al límite.**
   - Mínimos bajo carga: 9.6–9.9 V.
   - En 141 la Pixhawk avisó `Potential Thrust Loss` (motor 3 saturado) a 9.9 V y 16 A.
   - Cortar a ~10.5 V en reposo, como ya se dijo.
5. Los 3 cancelados son de activación: pad cerca del borde de la imagen, o el piloto salió de GUIDED. No son fallas del control.

## Siguientes pasos
1. **BEC dedicado de ≥ 5 A para la Pi 5 antes de volar otra vez.** Revisar también el conector de alimentación de la Pi: hubo apagones al contacto.
2. Verificar en la Pi qué `aterrizaje_tiempo_real.py` va a correr (el bajado no tiene el punto 9) y volver a copiar el del repo.
3. **Hecho el 25 nov (punto 10 de `aterrizaje_tiempo_real.py`, solo compilado, no probado):**
   - límite de acercamiento: en el límite, la bajada del pad que se descuenta se acota a `--rt-v-pad-lim 0.05`.
     No toca el feedforward. Con eso, el toque queda limitado a ~0.30 m/s aunque el filtro diga −0.15;
   - posado: la cuenta solo se reinicia con |vz| ≥ `--rt-posado-v-max 0.15`, y se exige |vz| **promedio** < 0.08 en los últimos 0.3 s.
     En 124837 el promedio era ~0.04, así que habría salido.
   - No se agregó la señal de h_cam congelada.
   - Para volver a lo de estos vuelos: `--rt-v-pad-lim 0 --rt-posado-v-max 0.08`.
4. Copiar a la Pi con `dron_real_prueba/copiar_ajustes_20261123.sh` (copia este archivo y verifica el sha256).
5. Bajar los .bin de la Pixhawk de 140, 141 y 143 para ver qué hizo el dron tras cada apagón (no se bajaron).
