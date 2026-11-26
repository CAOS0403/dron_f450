# Prueba de la opción (c) en Gazebo (25 nov 2026)

**Opción (c), `--rt-a-pad-fase 0`** (experimental, apagada por defecto): la ventana de contacto solo se abre si la
aceleración vertical del pad estimada por el Kalman es ≤ 0, es decir, con el pad en la mitad alta de su movimiento.
La idea era que durante el compromiso el pad bajara o estuviera quieto. Usa solo el estado actual del filtro: sin
periodo, sin frecuencia y sin verdad de Gazebo.

**Configuración:**
- 10 intentos "como en vuelo" (azar 0.2–0.5 Hz, 15 cm + zigzag) y 10 con seno de 0.3 Hz y 25 cm + zigzag.
- Mismas semillas que los primeros 10 intentos de B5 en cada condición (pares con el código que voló).
- Todo lo demás como en B5. `tools/prueba_opcion_c.sh`, logs en `logs/B5c/`.

| | Pares | Éxito B5 / (c) | \|v_rel\| mediana B5 / (c) | > 0.35 m/s B5 / (c) | (c) más lento / más rápido (p signo) | e_xy mediana B5 / (c) [cm] | t mediana B5 / (c) [s] | Fallas de (c) |
|---|---|---|---|---|---|---|---|---|
| Como en vuelo | 10 | 9 / 7 | 0.26 / 0.35 | 4 / 5 | 3 / 7 (0.34) | 5.9 / 4.5 | 15.1 / 16.3 | e_xy 2, v_rel 0.64 1 |
| Seno 0.3 Hz | 10 | 9 / 7 | 0.28 / **0.44** | 1 / **8** | 0 / **9** (0.004) | 4.9 / 4.9 | 15.0 / 15.4 | e_xy 2, tiempo agotado 1 |
| **Total** | 20 | **18 / 14** (p McNemar 0.29) | 0.27 / **0.40** | 5 / 13 | 3 / 16 (**0.004**) | 5.3 / 4.7 | 15.1 / 15.4 | |

**Por qué empeora** (descomposición de la velocidad al tocar con la verdad de Gazebo):

| | Pad al tocar, mediana | Pad subiendo / bajando | Dron al tocar, mediana | v_rel mediana |
|---|---|---|---|---|
| Como en vuelo, B5 | +0.06 m/s | 7 / 2 | −0.28 m/s | −0.26 |
| Como en vuelo, (c) | −0.02 m/s | 4 / 5 | **−0.39 m/s** | −0.35 |
| Seno 0.3 Hz, B5 | +0.03 m/s | 5 / 4 | −0.24 m/s | −0.28 |
| Seno 0.3 Hz, (c) | +0.01 m/s | 4 / 4 | **−0.43 m/s** | −0.44 |

- **"Como en vuelo": la opción sí elige mejor la fase**, porque el pad sube menos al tocar. Pero el dron llega
  0.11 m/s más rápido. Al empezar el compromiso con el pad por bajar, el dron lo sigue hacia abajo (feedforward de
  la velocidad del pad y lazo de altura relativa). Con ~0.6 s de retardo vertical no frena cuando el pad se detiene
  en el valle y toca con la velocidad de bajada acumulada.
- **Seno de 0.3 Hz: ni siquiera elige la fase.** La aceleración estimada va 0.38 s detrás de la verdadera (Singer
  más latencias) y el semiperiodo es de 1.7 s; al tocar, el pad sube y baja igual que en B5. El dron baja aún más
  rápido.

**Conclusión:** la opción (c) no se adopta. Lo que limita la v_rel al tocar es el retardo de la respuesta vertical del
F450 (~0.3 s + 0.3 s): ni frenar antes (m1) ni elegir la fase del pad (c) lo compensan. Una mejora tendría que actuar
sobre la respuesta vertical, por ejemplo con más ganancia en el lazo de velocidad vertical del autopiloto (requiere
probar en el F450) o con un controlador que anticipe ese retardo con la fase prevista del pad.
