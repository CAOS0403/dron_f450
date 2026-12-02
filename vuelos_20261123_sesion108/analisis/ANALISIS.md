# Último vuelo: sesión 108 del grabador = log 46 de la Pixhawk (control `dron_real`)

Datos: `grabador/sesion_108`, `bin/46.bin` (vuelo), `bin/48.bin` (banco, reinicios de la Pi), `dron_real/`.
La hora de la Pi no es real (sin NTP ni RTC): los tiempos son de la Pixhawk (s desde su arranque).
Gráfica: `sesion_108.png` (eje en t_mono de la Pi; t_Pixhawk ≈ t_mono + 375.2 s).

## Timeline (log 46)
| t (s) | Qué |
|---|---|
| 16.98 | Arranca la Pi (MAVProxy pide el banner) |
| 82.4–315.5 | Failsafe de radio (desarmado), luego se recupera |
| 320.1–335.5 | Arma en STABILIZE, ALT_HOLD 1 s, desarma |
| **384.4** | **La Pi vuelve a arrancar**: se reinició entre 335 y 384 s → sesión 108 |
| 439.6 | Arma (STABILIZE); 446.8 ALT_HOLD (~1.3 m) |
| 467.3–470.8 | GUIDED_NOGPS #1: dron_real ve el pad (al 159 % del borde), 1.7 s y el piloto sale |
| 488.5–489.5 | GUIDED_NOGPS #2: el piloto sale mientras busca el pad |
| 497.4–509.8 | GUIDED_NOGPS #3: dron_real vuela 12 s a ~1.7 m, comandos de ±1° (máx 3.8°), oscilación ~1.1 Hz pequeña, thrust 0.5 (aún sin descender: mide el periodo de la plataforma) |
| **509.81** | **Último comando de la Pi (GUIA a 45 Hz → 0)**. Se cortan también grabador y logs de dron_real (CSV de 0 bytes) |
| 510.78 | El piloto pasa a ALT_HOLD (~1 s después, antes de GUID_TIMEOUT=3 s). Bien |
| 514–519 | Baja el gas, desciende a −0.4 m/s y toca suelo |
| 521.95 | Desarma. **Sin daños** |
| **564.4** | La Pi arranca otra vez (sesión 109) |

En el log 48 (banco, sin armar, 0.1–0.5 A) la Pi se reinicia **4 veces más** (sesiones 110–113) con la
Pixhawk encendida y estable.

## Diagnóstico
- **La Pi se apaga/reinicia por alimentación**, en vuelo y también en banco sin motores:
  - `vcgencmd get_throttled = 0x50000` en todos los arranques: bajo voltaje y throttling ya en los primeros 12 s.
  - La Pixhawk (su propio power module) no se reinicia nunca: Vcc 4.77–4.87 V todo el tiempo.
  - Ocurre también con 0.1 A de batería (log 48), así que no es solo la caída de la batería: el BEC/regulador,
    cable o conector de la Pi no da lo que pide una Pi 5 con cámara (hasta ~5 A en picos).
- Batería débil: 11.94 V en reposo → 10.85 V con 11.5 A y 10.43 V al final (3.48 V/celda). Resistencia ~95 mΩ.
  Esto empeora cualquier BEC al límite.
- Desde la SD: `bootfs` sano (chkdsk OK, config sin cambios), no es problema de la tarjeta.

## Control (dron_real)
- Mucho más estable que `aterrizar.py` (vuelos 256/257: ±10° a 0.65 Hz). Aquí ±1° y la Pixhawk lo sigue.
- Detecciones 26 Hz, imágenes de 10 ms de edad.
- Los dos primeros intentos los canceló el piloto. El tercero no llegó a descender porque la Pi se apagó
  a los 12 s (mide el periodo de la plataforma ~16 s antes de bajar).
- Aviso del propio script: `FS_GCS_ENABLE = 0` → sin failsafe si se cae la Pi.

## Recomendaciones
1. Fuente dedicada para la Pi 5: BEC 5 V ≥5 A desde la batería, cable corto/grueso, conector firme.
   Probar en banco ≥10 min con motores girando y `vcgencmd get_throttled` = `0x0`.
2. Batería cargada y sana (>12.4 V en reposo).
3. `FLTMODE` baja de CH5 en ALT_HOLD; `GUID_TIMEOUT` 1 s.
4. Con la Pi estable, repetir el intento #3 dejando >20 s en GUIDED_NOGPS para que mida el periodo y descienda.
