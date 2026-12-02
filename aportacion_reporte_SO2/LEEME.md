# Aportación de control (SO2) al reporte final: paquete de material

Equipo 2, *Camera-based accurate landing of a multirotor on oscillating platforms*. Trabajo de Carlos Alfredo Ortiz Salazar (control). Armado el 17-nov-2026 con los datos de vuelo hasta el 13-nov.

| Ruta | Qué es |
|---|---|
| `PROMPT_AGENTE.md` | Instrucciones para el agente que redactará la aportación |
| `RESULTADOS_SO2.md` | **Fuente de verdad:** números verificados, criterios de aceptación, limitaciones |
| `01_contexto/` | Plan del proyecto, propuesta, avance de laboratorio, PDF del anillo de marcadores, resúmenes previos para presentaciones |
| `02_historial_y_reportes/` | `HISTORIAL_TECNICO.md` (cronología y decisiones), reportes técnicos 1–4 para Alberto, cambios del 9-nov |
| `03_codigo/pi_mav/` | Código actual del Pi: `aterrizar.py` (programa principal), `aterrizaje_logic.py` (máquina de estados), `registro_logic.py` + `osc_z.py` (vuelo de registro y estimador de oscilación), `pad_multi.py` + `calibrar_pad.py` (anillo de marcadores), `pdff.py` (PD + compensación de inclinación), `fc.py` (MAVLink), `hover_1m.py` (hover), lanzadores `.sh` |
| `03_codigo/pi_aruco/` | Detector del pad (`pad_aruco.py`), cámara y video |
| `03_codigo/calibracion_pixhawk/` | Scripts de calibración y pruebas de la Pixhawk |
| `03_codigo/simulacion_y_pruebas/` | `sim_aterrizaje.py` (simulador propio de lazo cerrado) y pruebas con imágenes sintéticas |
| `03_codigo/versiones_anteriores/` | v1, v2, v3, v4 de la lógica y el detector lento, para comparar |
| `04_datos/vuelos_script/` | CSV del script de control, uno por sesión (V1–V6, ver `RESULTADOS_SO2.md` §2) |
| `04_datos/grabador/` | Grabador del Pixhawk a 50 Hz: `sesion_051` (V1, V2) completa; `sesion_063` parcial (V6) |
| `04_datos/parametros_y_calibracion/` | Parámetros de la Pixhawk (12-nov), calibración de la cámara, layout del anillo |
| `05_analisis/scripts/` | `metricas_vuelos.py` (métricas por intento), `figuras.py`, análisis previos |
| `05_analisis/salidas/` | `metricas_intentos.csv` y `metricas_vuelos.txt` |
| `06_figuras/` | 5 figuras PNG con etiquetas en inglés |

## Reproducir las métricas y las figuras

```bash
cd 05_analisis/scripts
python3 metricas_vuelos.py ../../04_datos/vuelos_script/*.csv > ../salidas/metricas_vuelos.txt
python3 figuras.py        # necesita numpy y matplotlib
```

## Lo que no está en el paquete

- Registros que quedaron en la Raspberry Pi sin bajar (estaba apagada al armar el paquete): `~/mav/logs/aterrizar_20261023_035511.csv` (13-nov, vuelos con v3 antes del anillo) y cualquier vuelo posterior, incluido el vuelo de registro con la plataforma oscilando si se hizo.
- Logs `.bin` de la Pixhawk (pesados; están en la microSD y en `f450_para_alberto/`) y el grabador de los vuelos del 11-nov (70 MB, en el zip de la entrega 3).
