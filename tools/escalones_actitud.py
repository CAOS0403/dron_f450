#!/usr/bin/env python3
r"""
Prueba de escalones de actitud del F450 en Gazebo + SITL (17 nov 2026).

Sin el script de control y SIN perturbacion: mide la respuesta de actitud del modelo
(models/f450_downcam + sitl/f450_sitl.parm) para compararla con la medida en el F450 real
(vuelos del 10-12 nov: retardo 0.10-0.18 s, tau 0.15-0.27 s, inclinacion ~1.2 veces la pedida).

  1. lanza Gazebo (plataforma quieta) y SITL con tools/campana_gazebo.py, verifica los
     parametros del F450, despega en GUIDED a --alt m (marco local) lejos de la plataforma;
  2. GUIDED_NOGPS y SET_ATTITUDE_TARGET como el script de aterrizaje (mascara 7, empuje 0.5 =
     mantener altura), 50 Hz: escalones +A, 0, -A, 0 de --t-escalon s en roll y en pitch para cada
     amplitud de --amps; entre series vuelve a GUIDED y se recentra;
  3. registra a 50 Hz (tiempo del autopiloto): actitud pedida, ATTITUDE, LOCAL_POSITION_NED;
  4. ajusta por escalon un primer orden con retardo (ganancia K, retardo T, tau) de la actitud
     medida, y la aceleracion horizontal (dv/dt, marco del dron) contra g tan(actitud pedida) y
     g tan(actitud medida).

Uso:  python3 tools/escalones_actitud.py --nombre escalones_17nov
Salida: logs/<nombre>/escalones.csv, resumen.txt (y los logs de Gazebo/SITL).
"""
import argparse
import csv
import math
import os
import sys
import threading
import time

import numpy as np

AQUI = os.path.dirname(os.path.abspath(__file__))
RAIZ = os.path.dirname(AQUI)
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(RAIZ, "scripts"))
import campana_gazebo as cg               # noqa: E402
from aterrizaje_pd_ff import quat_euler    # noqa: E402

G = 9.81


class Registro:
    """ATTITUDE y LOCAL_POSITION_NED a 50 Hz con su time_boot, por una conexion propia
    (tcp:5763, SERIAL2 de SITL) para no quitarle mensajes al piloto."""

    def __init__(self, url="tcp:127.0.0.1:5763"):
        from pymavlink import mavutil
        self.m = mavutil.mavlink_connection(url, source_system=253, source_component=190)
        if self.m.wait_heartbeat(timeout=60) is None:
            raise SystemExit("Sin HEARTBEAT en 5763")
        for msg_id in (30, 32):                       # ATTITUDE, LOCAL_POSITION_NED a 50 Hz
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         msg_id, 20000, 0, 0, 0, 0, 0)
        self.att = []      # (tb, roll, pitch, yaw)
        self.pos = []      # (tb, vN, vE, z)
        self.lock = threading.Lock()
        threading.Thread(target=self._rx, daemon=True).start()

    def _rx(self):
        while True:
            try:
                msg = self.m.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED"], blocking=True, timeout=0.5)
            except Exception:
                time.sleep(0.2)
                continue
            if msg is None:
                continue
            with self.lock:
                if msg.get_type() == "ATTITUDE":
                    self.att.append((msg.time_boot_ms * 1e-3, msg.roll, msg.pitch, msg.yaw))
                else:
                    self.pos.append((msg.time_boot_ms * 1e-3, msg.vx, msg.vy, msg.z))

    def ultimo_tb(self):
        with self.lock:
            return self.att[-1][0] if self.att else None


def enviar_actitud(pil, roll, pitch, yaw, empuje=0.5):
    q = quat_euler(roll, pitch, yaw)
    pil.m.mav.set_attitude_target_send(0, pil.m.target_system, pil.m.target_component, 7,
                                       q, 0.0, 0.0, 0.0, empuje)


def serie(pil, reg, eje, amp, t_esc, yaw, cmds):
    """+amp, 0, -amp, 0 en el eje ('roll' o 'pitch'); guarda (tb, roll_c, pitch_c)."""
    pil.modo(cg.GUIDED_NOGPS)
    cg.esperar(lambda: pil["modo"] == cg.GUIDED_NOGPS, 5)
    for valor in (amp, 0.0, -amp, 0.0):
        r_c = math.radians(valor) if eje == "roll" else 0.0
        p_c = math.radians(valor) if eje == "pitch" else 0.0
        t0 = time.time()
        while time.time() - t0 < t_esc:
            enviar_actitud(pil, r_c, p_c, yaw)
            tb = reg.ultimo_tb()
            if tb is not None:
                cmds.append((tb, r_c, p_c))
            time.sleep(0.02)


def ajustar(t, y, u, t0, t1):
    """Primer orden con retardo: y = K u (1 - exp(-(t - t0 - T) / tau)) desde y(t0).
    Ajuste por rejilla de T y tau, K por minimos cuadrados. -> (K, T, tau, rms)."""
    sel = (t >= t0) & (t < t1)
    ts, ys = t[sel] - t0, y[sel] - y[sel][0]
    if len(ts) < 10 or abs(u) < 1e-6:
        return None
    mejor = None
    for T in np.arange(0.0, 0.41, 0.01):
        for tau in np.arange(0.02, 0.61, 0.01):
            f = np.where(ts > T, 1.0 - np.exp(-(ts - T) / tau), 0.0) * u
            den = float(f @ f)
            if den <= 0:
                continue
            K = float(f @ ys) / den
            rms = float(np.sqrt(np.mean((ys - K * f) ** 2)))
            if mejor is None or rms < mejor[3]:
                mejor = (K, T, tau, rms)
    return mejor


def analizar(dir_out, t_esc):
    att = np.array([[float(x) for x in r] for r in csv.reader(open(os.path.join(dir_out, "att.csv")))])
    pos = np.array([[float(x) for x in r] for r in csv.reader(open(os.path.join(dir_out, "pos.csv")))])
    cmd = np.array([[float(x) for x in r] for r in csv.reader(open(os.path.join(dir_out, "cmd.csv")))])
    t = att[:, 0]
    # aceleracion horizontal (dv/dt de LOCAL_POSITION_NED suavizada), al marco del dron
    vN = np.interp(t, pos[:, 0], pos[:, 1])
    vE = np.interp(t, pos[:, 0], pos[:, 2])
    k = 5
    aN = np.gradient(np.convolve(vN, np.ones(k) / k, "same"), t)
    aE = np.gradient(np.convolve(vE, np.ones(k) / k, "same"), t)
    yaw = att[:, 3]
    a_ad = np.cos(yaw) * aN + np.sin(yaw) * aE           # adelante
    a_de = -np.sin(yaw) * aN + np.cos(yaw) * aE          # derecha
    lineas = []
    filas = []
    # escalones: cambios del comando dentro de una serie (muestras a < 0.5 s); el primero de
    # cada serie parte de la actitud nivelada (GUIDED quieto)
    escalones = []
    prev = None
    for tb, rc, pc in cmd:
        if prev is None or tb - prev[0] > 0.5:
            ant = (0.0, 0.0)
        else:
            ant = (prev[1], prev[2])
        if abs(rc - ant[0]) > 1e-4:
            escalones.append((tb, "roll", rc - ant[0], rc))
        if abs(pc - ant[1]) > 1e-4:
            escalones.append((tb, "pitch", pc - ant[1], pc))
        prev = (tb, rc, pc)
    for t0, nombre, du, nuevo_c in escalones:
        m = att[:, 1] if nombre == "roll" else att[:, 2]
        acc, signo = (a_de, 1.0) if nombre == "roll" else (a_ad, -1.0)
        res = ajustar(t, m, du, t0, t0 + t_esc)
        if res is None:
            continue
        K, T, tau, rms = res
        # estado casi estacionario: ultimo 40 % del escalon
        sel = (t >= t0 + 0.6 * t_esc) & (t < t0 + t_esc)
        if sel.sum() < 5:
            continue
        a_med = float(np.mean(acc[sel])) * signo
        ang_m = float(np.mean(m[sel]))
        filas.append(dict(eje=nombre, escalon_grados=math.degrees(du), K=K, T=T, tau=tau, rms=rms,
                          a=a_med, g_tan_c=G * math.tan(nuevo_c), g_tan_m=G * math.tan(ang_m)))
    if not filas:
        return "sin escalones"
    with open(os.path.join(dir_out, "escalones.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(filas[0]))
        w.writeheader()
        w.writerows(filas)
    K = np.array([f["K"] for f in filas])
    T = np.array([f["T"] for f in filas])
    tau = np.array([f["tau"] for f in filas])
    # ganancia de aceleracion: a vs g tan(angulo) en los tramos con angulo distinto de 0
    con = [f for f in filas if abs(f["g_tan_c"]) > 0.1]
    k_c = np.median([f["a"] / f["g_tan_c"] for f in con]) if con else math.nan
    k_m = np.median([f["a"] / f["g_tan_m"] for f in con if abs(f["g_tan_m"]) > 0.05]) if con else math.nan
    lineas.append(f"{len(filas)} escalones (roll y pitch).")
    lineas.append(f"Actitud medida / pedida: ganancia K mediana {np.median(K):.2f} "
                  f"(p25 {np.percentile(K, 25):.2f}, p75 {np.percentile(K, 75):.2f})")
    lineas.append(f"Retardo T mediano {np.median(T):.2f} s, tau mediana {np.median(tau):.2f} s")
    lineas.append(f"Aceleracion horizontal / (g tan(pedido)): {k_c:.2f};  / (g tan(medido)): {k_m:.2f}")
    lineas.append("F450 real (10-12 nov): retardo 0.10-0.18 s, tau 0.15-0.27 s, inclinacion ~1.2 x la pedida.")
    for eje in ("roll", "pitch"):
        fs = [f for f in filas if f["eje"] == eje]
        if fs:
            lineas.append(f"  {eje}: K {np.median([f['K'] for f in fs]):.2f}, T {np.median([f['T'] for f in fs]):.2f} s, "
                          f"tau {np.median([f['tau'] for f in fs]):.2f} s")
    return "\n".join(lineas)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nombre", default="escalones")
    ap.add_argument("--amps", type=float, nargs="+", default=[2.0, 4.0], help="amplitudes [grados]")
    ap.add_argument("--t-escalon", type=float, default=1.5)
    ap.add_argument("--alt", type=float, default=1.6)
    ap.add_argument("--repeticiones", type=int, default=2)
    ap.add_argument("--sesion", default="esc")
    ap.add_argument("--solo-analizar", action="store_true")
    a = ap.parse_args()
    dir_out = os.path.join(RAIZ, "logs", a.nombre)
    os.makedirs(dir_out, exist_ok=True)
    if not a.solo_analizar:
        sa = argparse.Namespace(sesion=a.sesion, freq=0.1, amp=0.0, xy=None, xy_retraso=0.0)
        cg.lanzar_sesion(sa, dir_out)
        try:
            pil = cg.Piloto()
            reg = Registro()
            cg.esperar(lambda: pil["modo"] is not None, 20)
            with open(os.path.join(dir_out, "parametros.txt"), "w") as log:
                cg.verificar_parametros(pil, os.path.join(RAIZ, "sitl", "f450_sitl.parm"), log)
            cg.esperar(lambda: any("origin set" in x or "using GPS" in x for x in pil.textos), 60)
            args_vuelo = argparse.Namespace(alt_piloto=a.alt)
            if not cg.preparar_vuelo(pil, args_vuelo, sys.stdout):
                raise SystemExit("no despego")
            cmds = []
            for rep in range(a.repeticiones):
                for amp in a.amps:
                    for eje in ("roll", "pitch"):
                        # recentrar sobre el punto de despegue (1.5 m al sur de la plataforma), quieto
                        pil.modo(cg.GUIDED)
                        cg.esperar(lambda: pil["modo"] == cg.GUIDED, 5)
                        t0 = time.time()
                        while time.time() - t0 < 6.0:
                            pil.ir(-1.5, 0.0, a.alt)
                            time.sleep(0.1)
                        yaw = pil["yaw"]
                        serie(pil, reg, eje, amp, a.t_escalon, yaw, cmds)
                        print(f"  serie {rep + 1}: {eje} +-{amp} grados", flush=True)
            pil.modo(cg.GUIDED)
            with reg.lock:
                np.savetxt(os.path.join(dir_out, "att.csv"), np.array(reg.att), delimiter=",")
                np.savetxt(os.path.join(dir_out, "pos.csv"), np.array(reg.pos), delimiter=",")
            np.savetxt(os.path.join(dir_out, "cmd.csv"), np.array(cmds), delimiter=",")
        finally:
            cg.cerrar_sesion(sa)
    txt = analizar(dir_out, a.t_escalon)
    print(txt)
    with open(os.path.join(dir_out, "resumen.txt"), "w") as fh:
        fh.write(txt + "\n")


if __name__ == "__main__":
    main()
