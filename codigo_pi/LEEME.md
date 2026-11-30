# Primer control (`aterrizar.py`): histórico

Control propio de la Pi, usado hasta el 20 nov 2026 y reemplazado por `dron_real_prueba/`. Se conserva como evidencia.
En la Pi vive en `~/mav` y `~/aruco`. No correrlo junto con `dron_real`: comparten cámara y puerto MAVLink.

| Archivos | Qué son |
|---|---|
| `aterrizar.py`, `aterrizar.sh` | Programa principal y lanzador |
| `aterrizaje_logic.py`, `aterrizaje_osc_logic.py` | Máquina de estados; la segunda, para la plataforma que oscila en Z |
| `registro_logic.py`, `osc_z.py` | Vuelo de registro y estimador de la oscilación |
| `pad_aruco.py`, `pad_multi.py`, `calibrar_pad.py` | Detector, pose fusionada y calibración del anillo |
| `pdff.py`, `fc.py` | PD con compensación de inclinación y enlace MAVLink |
| `sim_aterrizaje.py`, `test_*.py` | Simulador propio y pruebas |
| `aterrizaje_logic_v3.py`, `_v4.py`, `pad_aruco_v1.py` | Versiones anteriores |
| `pad_layout_*.json` | Posiciones del anillo; la última es `20261119` |

Historia completa: [docs/HISTORIA_Y_ESTADO.md](../docs/HISTORIA_Y_ESTADO.md).
