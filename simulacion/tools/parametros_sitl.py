#!/usr/bin/env python3
"""Pasa los parametros del Pixhawk real (archivo .param de Mission Planner / MAVProxy) a un
archivo para SITL (sitl/f450_sitl.parm), dejando solo los que definen como vuela el dron.

Uso:  python3 tools/parametros_sitl.py f450_20261112.param [-o sitl/f450_sitl.parm]

Se copian:  ATC_* (lazos de actitud), PSC_* (posicion y velocidad), MOT_PWM/SPIN/THST (motores),
            WP_* y LAND_SPD* (velocidades), GUID_*, filtros de la IMU.
NO se copian (son del hardware real y romperian la simulacion): calibraciones (INS_*OFFS,
            COMPASS_*, AHRS_TRIM*, BARO*), FRAME_* y SERVO* (el modelo de Gazebo usa el orden de
            motores del Iris), puertos SERIAL*, BRD_*, radio RC*, FLTMODE*, bateria y failsafes
            (BATT_*, FS_*), EK3_* (en SITL hay GPS simulado), ARMING_*, LOG_*.
Se agrega:  FRAME_CLASS 1 / FRAME_TYPE 1 (los borra la opcion -w de sim_vehicle.py).
"""
import argparse
import os
import re

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
COPIAR = [r"ATC_", r"PSC_", r"MOT_PWM_(MIN|MAX)$", r"MOT_SPIN_(MIN|MAX|ARM)$", r"MOT_THST_(EXPO|HOVER)$",
          r"MOT_HOVER_LEARN$", r"MOT_YAW_HEADROOM$", r"MOT_SPOOL_TIME$", r"WP_(SPD|ACC)", r"LAND_SPD",
          r"GUID_", r"INS_(GYRO|ACCEL)_FILTER$"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("param")
    ap.add_argument("-o", "--salida", default=os.path.join(RAIZ, "sitl", "f450_sitl.parm"))
    a = ap.parse_args()
    filas = []
    for linea in open(a.param):
        linea = linea.split("#")[0].strip()
        p = re.split(r"[,\s]+", linea)
        if len(p) >= 2 and any(re.match(r, p[0]) for r in COPIAR):
            filas.append((p[0], p[1]))
    with open(a.salida, "w") as f:
        f.write(f"# Parametros del F450 real para SITL (modelo f450_downcam de Gazebo).\n"
                f"# GENERADO por tools/parametros_sitl.py desde {os.path.basename(a.param)}: {len(filas)} parametros.\n"
                "# Uso: sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console \\\n"
                "#          -w --add-param-file=$HOME/dron_f450/simulacion/sitl/f450_sitl.parm\n"
                "# (-w solo la primera vez; despues, el mismo comando sin -w ni --add-param-file).\n"
                "# Los nombres son los de ArduCopter 4.7. Un SITL mas viejo ignora los que no conoce.\n"
                "FRAME_CLASS 1\nFRAME_TYPE 1\n")
        for n, v in filas:
            f.write(f"{n} {v}\n")
    print(f"{a.salida}: {len(filas)} parametros")


if __name__ == "__main__":
    main()
