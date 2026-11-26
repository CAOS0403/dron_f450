# Campaña B5v2: brazo m1 en todas las condiciones de B5 (25 nov 2026)

m1 = `--rt-t-prev 0.5`: límite de acercamiento con la altura prevista 0.5 s adelante. Es experimental y está
apagado por defecto. Todo lo demás es igual a B5: el código que voló, realismo B5 y sin la frecuencia en el control.
**Mismas semillas que B5, intento por intento** (pares). Principal y original: 70 intentos nuevos
(`tools/campana_b5v2.sh`, `logs/B5v2/`). "Como en vuelo": las 20 corridas con m1 de B5. Paquete:
`dron_paper_B5v2/` (`tools/paquete_b5v2.py`).

| Condición | Pares | Éxito B5 / m1 | Discordantes (solo B5 / solo m1) | p McNemar | \|v_rel\| mediana B5 / m1 | > 0.35 B5 / m1 | > 0.5 B5 / m1 | e_xy > 10 cm B5 / m1 |
|---|---|---|---|---|---|---|---|---|
| Seno 0.1 Hz | 20 | 19 / 18 | 2 / 1 | 1.00 | 0.25 / 0.25 | 0 / 0 | 0 / 0 | 1 / 2 |
| Seno 0.2 Hz | 20 | 15 / 16 | 2 / 3 | 1.00 | 0.26 / 0.25 | 4 / 2 | 0 / 0 | 5 / 4 |
| Seno 0.3 Hz | 20 | 18 / 18 | 2 / 2 | 1.00 | 0.30 / 0.40 | 4 / 12 | 0 / 2 | 2 / 1 |
| Como en vuelo | 20 | 17 / 19 | 1 / 3 | 0.63 | 0.27 / 0.26 | 7 / 5 | 2 / 0 | 3 / 1 |
| Original 0.126 Hz | 10 | 7 / 10 | 0 / 3 | 0.25 | 0.24 / 0.26 | 0 / 0 | 0 / 0 | 3 / 0 |
| **Principal** | 60 | **52 / 52** | 6 / 6 | 1.00 | 0.26 / 0.26 | 8 / 14 | 0 / 2 | 8 / 7 |
| **Total** | 90 | **76 / 81** (IC95 76–91 % / 82–95 %) | 7 / 12 | **0.36** | 0.26 / 0.26 | 15 / 19 | 2 / 2 | 14 / 8 |

**Fallas de m1 (9) y causa probable:**
- 7 toques a 10.0–13.3 cm del centro, por deriva lateral en el compromiso, como en B5.
- A 0.3 Hz, 1 toque a 0.95 m/s y 10.9 cm.
- A 0.3 Hz, 1 tiempo agotado tras abortos repetidos.

No hubo relevos. Abortos (B5 / m1): altura 59 / 57, en el compromiso 34 / 34, laterales 26 / 27, sin ventana X-Y
14 / **36**.

**Conclusión:**
- m1 no es mejor que el código que voló: 81 contra 76 de 90, con p = 0.36, y empate en la condición principal.
- No resuelve la sobreamplificación vertical. A 0.3 Hz toca más rápido (12 contra 4 toques por encima de 0.35 m/s)
  y produce el único toque por encima de 0.6 m/s y el único tiempo agotado.
- Mecanismo probable: frenar antes retrasa el compromiso a momentos peores frente al pad que sube, y la v_rel al
  tocar la decide el movimiento del pad.
- **No se recomienda pasarlo al dron real.** Queda como opción apagada por defecto.
