#!/usr/bin/env python3
"""
Instala failsafe_pi.lua en el Pixhawk 1 (ArduCopter 4.7.1) desde la Pi, por MAVProxy (23 nov 2026).

  python3 ~/dron_real/pixhawk/instalar_failsafe.py            # instala y reinicia el Pixhawk
  python3 ~/dron_real/pixhawk/instalar_failsafe.py --revisar  # solo dice si esta cargado
  python3 ~/dron_real/pixhawk/instalar_failsafe.py --quitar   # SCR_ENABLE 0 y reinicia

Que hace (SOLO con el dron DESARMADO; si esta armado no toca nada):
  1. sube failsafe_pi.lua a la SD del Pixhawk (APM/scripts/) por MAVFTP y lo vuelve a leer para
     comparar byte a byte,
  2. SCR_ENABLE = 1 (el resto de los parametros no cambia: GUID_TIMEOUT sigue en 3 s),
  3. reinicia el Pixhawk y espera el mensaje "FS_PI: cargado".
Puerto: udpin:127.0.0.1:14552 (el de lecturas de MAVProxy; el control usa la 14551).
"""
import argparse
import os
import sys
import tempfile
import time

from pymavlink import mavftp, mavutil

AQUI = os.path.dirname(os.path.abspath(__file__))
LUA = os.path.join(AQUI, "failsafe_pi.lua")
REMOTO = "APM/scripts/failsafe_pi.lua"


def conectar(url):
    m = mavutil.mavlink_connection(url, source_system=250, source_component=190)
    t0 = time.time()
    while time.time() - t0 < 20:
        hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
        if hb and hb.get_srcSystem() == 1 and hb.type != mavutil.mavlink.MAV_TYPE_GCS:
            m.target_system, m.target_component = 1, hb.get_srcComponent()
            return m, hb
    raise SystemExit("No llega el HEARTBEAT del Pixhawk por " + url)


def armado(m):
    hb = m.recv_match(type="HEARTBEAT", blocking=True, timeout=3,
                      condition="HEARTBEAT.type != 6")
    return hb is None or bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def leer_param(m, nombre):
    for _ in range(3):
        m.mav.param_request_read_send(m.target_system, m.target_component, nombre.encode(), -1)
        p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        while p is not None and p.param_id != nombre:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=2)
        if p is not None:
            return p.param_value
    return None


def poner_param(m, nombre, valor):
    for _ in range(3):
        m.mav.param_set_send(m.target_system, m.target_component, nombre.encode(), float(valor),
                             mavutil.mavlink.MAV_PARAM_TYPE_INT8)
        t0 = time.time()
        while time.time() - t0 < 2:
            p = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if p is not None and p.param_id == nombre and abs(p.param_value - valor) < 1e-6:
                return True
    return False


def ftp(m):
    return mavftp.MAVFTP(m, target_system=m.target_system, target_component=m.target_component)


def subir(m):
    f = ftp(m)
    for d in ("APM", "APM/scripts"):        # si ya existen da error: no importa
        f.cmd_mkdir([d])
    r = f.cmd_put([LUA, REMOTO])
    r = f.process_ftp_reply("put", timeout=60)
    if r.error_code != 0:
        raise SystemExit(f"MAVFTP put fallo ({r.error_code})")
    with tempfile.TemporaryDirectory() as d:
        local = os.path.join(d, "leido.lua")
        f = ftp(m)
        f.cmd_get([REMOTO, local])
        r = f.process_ftp_reply("get", timeout=60)
        if r.error_code != 0 or not os.path.exists(local):
            raise SystemExit(f"MAVFTP get fallo ({r.error_code})")
        if open(local, "rb").read() != open(LUA, "rb").read():
            raise SystemExit("El archivo leido del Pixhawk no coincide con el subido")
    print(f"Subido y verificado: {REMOTO}")


def reiniciar_y_esperar(m, url, esperar_texto):
    m.mav.command_long_send(m.target_system, m.target_component,
                            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
    print("Reiniciando el Pixhawk ...")
    time.sleep(3)
    t0 = time.time()
    visto = False
    while time.time() - t0 < 60:
        x = m.recv_match(type=["STATUSTEXT", "HEARTBEAT"], blocking=True, timeout=1)
        if x is None:
            continue
        if x.get_type() == "STATUSTEXT":
            if "FS_PI" in x.text or "Lua" in x.text or "script" in x.text.lower():
                print("  STATUSTEXT:", x.text)
            if esperar_texto and "FS_PI: cargado" in x.text:
                visto = True
                break
        elif not esperar_texto and time.time() - t0 > 15:
            break
    return visto


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="udpin:127.0.0.1:14552")
    ap.add_argument("--revisar", action="store_true")
    ap.add_argument("--quitar", action="store_true")
    a = ap.parse_args()
    m, hb = conectar(a.url)
    scr = leer_param(m, "SCR_ENABLE")
    print(f"Pixhawk: sistema {m.target_system}, SCR_ENABLE {scr}, GUID_TIMEOUT "
          f"{leer_param(m, 'GUID_TIMEOUT')}, FS_GCS_ENABLE {leer_param(m, 'FS_GCS_ENABLE')}, "
          f"MAV_GCS_SYSID {leer_param(m, 'MAV_GCS_SYSID')}")
    if scr is None:
        raise SystemExit("Este firmware no tiene SCR_ENABLE (sin scripting Lua).")
    if a.revisar:
        f = ftp(m)
        r = f.cmd_list(["APM/scripts"])
        r.display_message()
        return
    if armado(m):
        raise SystemExit("El dron esta ARMADO (o no se pudo saber): no toco nada. Desarma y repite.")
    if a.quitar:
        if poner_param(m, "SCR_ENABLE", 0):
            reiniciar_y_esperar(m, a.url, False)
            print("Failsafe quitado (SCR_ENABLE 0).")
        return
    subir(m)
    if int(scr) != 1 and not poner_param(m, "SCR_ENABLE", 1):
        raise SystemExit("No pude poner SCR_ENABLE = 1")
    if reiniciar_y_esperar(m, a.url, True):
        print("LISTO: el Pixhawk cargo failsafe_pi.lua.")
    else:
        print("AVISO: no vi 'FS_PI: cargado' en 60 s. Revisa con --revisar y en Mission Planner "
              "(Mensajes); si dice 'out of memory', sube SCR_HEAP_SIZE.")
        sys.exit(1)


if __name__ == "__main__":
    main()
