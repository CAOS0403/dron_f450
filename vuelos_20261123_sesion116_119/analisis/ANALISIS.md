# Vuelos del 23 nov 2026: sesiones 116 y 119 del grabador (control `dron_real`)

Bajados de la Pi por `ssh pi-v6` (`throttled=0x0` en ese encendido). Hora de la Pi no real (sin NTP).
- `grabador_vuelo/datos/sesion_116`, `sesion_119`: vuelos con GUIDED_NOGPS; `sesion_118`: sin armar.
- `dron_real/logs_real/`: consolas, CSV de cada intento y `resumen.csv`.

| | Intento 1 (`aterrizaje_20261023_102038`) | Intento 2 (`..._102335`) |
|---|---|---|
| Resultado | aterrizó | aterrizó |
| Tiempo | 42.5 s, 1 aborto | 21.2 s, 0 abortos |
| RMS altura / e_xy | 3.3 cm / 8.1 cm | 2.8 cm / 5.8 cm |
| Contacto | e_xy 4.3 cm, v_rel −0.32 m/s | e_xy 7.5 cm, v_rel −0.02 m/s |
| Periodo medido en línea | 8.50 s a los 39 s | nunca |
| Espera de sincronía | 16.6 s, salió por "sin sincronia en 15 s" | 16.6 s, igual |

Conclusión: el control es estable. La sincronía por fase (`--sync-modo fase`) no actuó en ninguno de los dos intentos:
se aterrizó por el respaldo de tiempo y la v_rel quedó al azar. El profesor pide un control en tiempo real,
sin depender de la frecuencia (caso lancha): ver `prompts_agentes/`.
