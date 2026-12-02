#!/usr/bin/env python3
"""
Panel de ordenes de alto nivel para el F450, desde el navegador: armar, despegar a una altura,
cambiar de altura, mantener, aterrizar y desarmar. Sin radio y sin GPS.

Como funciona (igual en simulacion y en el dron real):
  - Despegar, cambiar de altura y mantener: modo GUIDED_NOGPS. El panel manda SET_ATTITUDE_TARGET a 20 Hz
    con el dron NIVELADO (roll = pitch = 0, rumbo fijo) y el empuje como tasa de subida
    (GUID_OPTIONS = 0: 0.5 = mantener altura). La altura la mantiene el propio Pixhawk.
  - Aterrizar: modo LAND (baja vertical y desarma al tocar el piso).
  - Si el panel deja de mandar 3 s (GUID_TIMEOUT), el Pixhawk se nivela y mantiene la altura solo.
  - Sin GPS no hay posicion horizontal: el dron puede derivar de lado. Eso es real; en la jaula, ojo.

Uso:
  simulacion:  python3 panel_dron.py --mav tcp:127.0.0.1:5760
  dron real:   python3 panel_dron.py --mav udpin:127.0.0.1:14552 --real     (en la Pi; radio encendido como seguro)
Luego abre http://localhost:8080 (o http://10.42.0.1:8080 si corre en la Pi).
"""
import argparse
import collections
import math
import threading
import time

from flask import Flask, jsonify, request
from pymavlink import mavutil

GUIDED_NOGPS, LAND, STABILIZE = 20, 9, 0
mav = mavutil.mavlink
lock = threading.Lock()
est = {"conectado": False, "armado": False, "modo": "?", "alt": 0.0, "vz": 0.0, "roll": 0.0, "pitch": 0.0,
       "yaw": 0.0, "bat": 0.0, "acel": 0, "orden": "ninguna", "objetivo": None, "textos": collections.deque(maxlen=8),
       "hist": collections.deque(maxlen=600)}
ctl = {"activo": False, "objetivo": None, "yaw0": 0.0}
alt0 = [0.0]   # altura del barometro al armar: la altura se mide desde ahi (el barometro deriva)


def q_yaw(yaw):
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


class Dron:
    def __init__(self, url, alt_max, real):
        self.alt_max, self.real = alt_max, real
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.m.wait_heartbeat(timeout=60)
        with lock:
            est["conectado"] = True
        self.tx = threading.Lock()
        for i, hz in ((30, 20), (33, 20), (74, 10), (1, 2)):
            self.cmd(mav.MAV_CMD_SET_MESSAGE_INTERVAL, i, int(1e6 / hz))
        threading.Thread(target=self.rx, daemon=True).start()
        threading.Thread(target=self.lazo, daemon=True).start()

    def cmd(self, c, *p):
        p = list(p) + [0] * (7 - len(p))
        with self.tx:
            self.m.mav.command_long_send(1, 1, c, 0, *p)

    def poner_modo(self, modo):
        self.cmd(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, modo)

    def rx(self):
        while True:
            x = self.m.recv_match(blocking=True, timeout=1)
            if x is None or x.get_srcSystem() != 1:
                continue
            t = x.get_type()
            with lock:
                if t == "HEARTBEAT" and x.get_srcComponent() == 1:
                    est["armado"] = bool(x.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
                    est["modo_n"] = x.custom_mode
                    est["modo"] = mavutil.mode_mapping_acm.get(x.custom_mode, str(x.custom_mode))
                elif t == "GLOBAL_POSITION_INT":
                    est["alt_baro"] = x.relative_alt / 1000
                    est["alt"], est["vz"] = est["alt_baro"] - alt0[0], -x.vz / 100
                    est["hist"].append((time.time(), est["alt"]))
                elif t == "ATTITUDE":
                    est["roll"], est["pitch"], est["yaw"] = (math.degrees(x.roll), math.degrees(x.pitch), x.yaw)
                elif t == "SYS_STATUS":
                    est["bat"] = x.voltage_battery / 1000
                elif t == "VFR_HUD":
                    est["acel"] = x.throttle
                elif t == "STATUSTEXT":
                    est["textos"].appendleft(time.strftime("%H:%M:%S ") + x.text)

    def lazo(self):
        """20 Hz: mientras haya orden activa y el dron este armado en GUIDED_NOGPS, manda actitud nivelada."""
        while True:
            time.sleep(0.05)
            with lock:
                activo, obj = ctl["activo"], ctl["objetivo"]
                armado, modo, alt = est["armado"], est.get("modo_n"), est["alt"]
            if not activo:
                continue
            if modo != GUIDED_NOGPS or (not armado and time.time() - ctl.get("t_arm", 0) > 3):
                with lock:   # alguien cambio de modo o se desarmo: el panel suelta el control
                    ctl["activo"] = False
                    est["orden"] = "suelto (modo %s)" % est["modo"]
                continue
            vz = 0.0                                  # m/s, arriba +
            if obj is not None:
                err = obj - alt
                if abs(err) > 0.10:
                    vz = max(-0.4, min(0.5, 0.8 * err))
                    if 0 < vz < 0.2:
                        vz = 0.2
                    elif -0.2 < vz < 0:
                        vz = -0.2
            empuje = 0.5 + 0.5 * vz / (2.5 if vz >= 0 else 1.5)   # WP_SPD_UP / WP_SPD_DN
            with self.tx:
                self.m.mav.set_attitude_target_send(0, 1, 1, 0b00000111, q_yaw(ctl["yaw0"]), 0, 0, 0,
                                                    max(0.0, min(1.0, empuje)))

    # ---------------- ordenes ----------------
    def armar(self):
        with lock:
            if est["armado"]:
                return "ya esta armado"
            ctl["yaw0"] = est["yaw"]
            alt0[0] = est.get("alt_baro", 0.0)      # altura 0 = donde esta al armar
        self.poner_modo(GUIDED_NOGPS)
        time.sleep(0.5)
        self.cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        with lock:
            ctl.update(activo=True, objetivo=0.0, t_arm=time.time())
            est["orden"] = "armado en tierra"
        return "armando en GUIDED_NOGPS (mira los mensajes si no arma)"

    def ir_altura(self, h):
        h = max(0.0, min(self.alt_max, h))
        with lock:
            if not est["armado"]:
                return "primero arma"
            if est.get("modo_n") != GUIDED_NOGPS:
                self.poner_modo(GUIDED_NOGPS)
            ctl["yaw0"] = est["yaw"] if not ctl["activo"] else ctl["yaw0"]
            ctl.update(activo=True, objetivo=h)
            est["orden"] = "ir a %.2f m" % h
        return "subiendo/bajando a %.2f m" % h

    def mantener(self):
        with lock:
            if not est["armado"]:
                return "no esta armado"
            ctl.update(activo=True, objetivo=est["alt"])
            est["orden"] = "mantener %.2f m" % est["alt"]
        return "mantener altura actual"

    def aterrizar(self):
        with lock:
            ctl["activo"] = False
            est["orden"] = "aterrizar (LAND)"
        self.poner_modo(LAND)
        return "modo LAND: baja vertical y desarma al tocar"

    def desarmar(self):
        with lock:
            if est["alt"] > 0.3 and est["armado"]:
                return "esta en el aire (%.2f m): usa ATERRIZAR o EMERGENCIA" % est["alt"]
            ctl["activo"] = False
            est["orden"] = "desarmar"
        self.cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        return "desarmando"

    def emergencia(self):
        with lock:
            ctl["activo"] = False
            est["orden"] = "EMERGENCIA: motores apagados"
        self.cmd(mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 21196)
        return "MOTORES APAGADOS (si estaba en el aire, se cae)"


PAGINA = """<!doctype html><html><head><meta charset="utf-8"><title>Panel F450</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font-family:sans-serif;background:#14161a;color:#e8e8e8;margin:0;padding:14px;max-width:760px}
h1{font-size:20px;margin:4px 0 10px}.fila{display:flex;gap:8px;flex-wrap:wrap;margin:8px 0}
button{font-size:17px;padding:12px 16px;border:0;border-radius:8px;cursor:pointer;color:#fff;background:#3a4f7a}
button.verde{background:#2f7d4f}button.ama{background:#9a6b12}button.rojo{background:#a83232}button.gris{background:#555}
.k{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}.c{background:#20242b;border-radius:8px;padding:8px}
.c b{display:block;font-size:22px}.c span{font-size:12px;color:#9aa}input{font-size:17px;width:70px;padding:8px}
#msg{min-height:22px;color:#ffd27a}#tx{font-size:12px;color:#9aa;white-space:pre-line}canvas{background:#20242b;border-radius:8px;width:100%}
.aviso{background:#5a1f1f;padding:8px;border-radius:8px;margin-bottom:8px}</style></head><body>
<h1>Panel F450 <span id="tipo" style="font-size:14px;color:#9aa"></span></h1>
<div id="aviso_real" class="aviso" style="display:none">DRON REAL: radio encendido con la perilla VrB a mano para desarmar. Jaula cerrada, nadie cerca.</div>
<div class="k">
<div class="c"><span>estado</span><b id="armado">-</b></div><div class="c"><span>modo</span><b id="modo">-</b></div>
<div class="c"><span>altura [m]</span><b id="alt">-</b></div><div class="c"><span>sube [m/s]</span><b id="vz">-</b></div>
<div class="c"><span>roll / pitch</span><b id="rp">-</b></div><div class="c"><span>bateria</span><b id="bat">-</b></div>
<div class="c"><span>acelerador</span><b id="acel">-</b></div><div class="c"><span>orden</span><b id="orden" style="font-size:14px">-</b></div></div>
<canvas id="g" width="720" height="140"></canvas>
<div class="fila"><button class="verde" onclick="ord('armar')">Armar</button>
Altura <input id="h" type="number" step="0.1" min="0" value="1.0"> m
<button onclick="ord('altura?h='+document.getElementById('h').value)">Despegar / ir a altura</button>
<button class="ama" onclick="ord('mantener')">Mantener aqui</button></div>
<div class="fila"><button class="ama" onclick="ord('aterrizar')">Aterrizar</button>
<button class="gris" onclick="ord('desarmar')">Desarmar (en el piso)</button>
<button class="rojo" onclick="if(confirm('Apagar motores YA? Si esta en el aire se cae.'))ord('emergencia')">EMERGENCIA: apagar motores</button></div>
<div id="msg"></div><div id="tx"></div>
<script>
async function ord(o){const r=await fetch('/orden/'+o,{method:'POST'});document.getElementById('msg').textContent=(await r.json()).msg}
const g=document.getElementById('g').getContext('2d');
async function est(){const j=await (await fetch('/estado')).json();
 document.getElementById('tipo').textContent=j.real?'(DRON REAL)':'(simulacion)';
 document.getElementById('aviso_real').style.display=j.real?'block':'none';
 const a=document.getElementById('armado');a.textContent=j.armado?'ARMADO':'desarmado';a.style.color=j.armado?'#ff6b6b':'#7dde92';
 document.getElementById('modo').textContent=j.modo;document.getElementById('alt').textContent=j.alt.toFixed(2);
 document.getElementById('vz').textContent=j.vz.toFixed(2);document.getElementById('rp').textContent=j.roll.toFixed(1)+' / '+j.pitch.toFixed(1);
 document.getElementById('bat').textContent=j.bat.toFixed(2)+' V';document.getElementById('acel').textContent=j.acel+' %';
 document.getElementById('orden').textContent=j.orden;document.getElementById('tx').textContent=j.textos.join('\\n');
 g.clearRect(0,0,720,140);const h=j.hist;if(h.length>1){const t1=h[h.length-1][0],amax=Math.max(1.5,...h.map(p=>p[1]))*1.1;
  g.strokeStyle='#555';g.beginPath();g.moveTo(0,140-140*j.objetivo/amax);g.lineTo(720,140-140*j.objetivo/amax);g.stroke();
  g.strokeStyle='#6fb3ff';g.lineWidth=2;g.beginPath();h.forEach((p,i)=>{const x=720-(t1-p[0])*12,y=140-140*p[1]/amax;i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();
  g.fillStyle='#9aa';g.fillText('altura (ultimo minuto), linea gris = objetivo; escala '+amax.toFixed(1)+' m',6,12)}}
setInterval(est,250);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mav", default="tcp:127.0.0.1:5760")
    ap.add_argument("--puerto", type=int, default=8080)
    ap.add_argument("--altura-max", type=float, default=2.0, help="altura maxima permitida [m]")
    ap.add_argument("--real", action="store_true", help="es el dron real (muestra avisos)")
    a = ap.parse_args()
    print(f"Conectando a {a.mav} ...", flush=True)
    d = Dron(a.mav, a.altura_max, a.real)
    app = Flask(__name__)

    @app.get("/")
    def raiz():
        return PAGINA

    @app.get("/estado")
    def estado():
        with lock:
            j = {k: v for k, v in est.items() if k not in ("textos", "hist")}
            j["textos"] = list(est["textos"])
            t0 = time.time()
            j["hist"] = [p for p in est["hist"] if t0 - p[0] < 60]
            j["objetivo"] = ctl["objetivo"] if ctl["activo"] and ctl["objetivo"] is not None else 0
            j["real"] = a.real
        return jsonify(j)

    @app.post("/orden/<nombre>")
    def orden(nombre):
        f = {"armar": d.armar, "mantener": d.mantener, "aterrizar": d.aterrizar, "desarmar": d.desarmar,
             "emergencia": d.emergencia}
        if nombre == "altura":
            msg = d.ir_altura(float(request.args.get("h", "1.0")))
        elif nombre in f:
            msg = f[nombre]()
        else:
            msg = "orden desconocida"
        print(time.strftime("%H:%M:%S"), nombre, "->", msg, flush=True)
        return jsonify(msg=msg)

    print(f"Panel listo: http://localhost:{a.puerto}", flush=True)
    app.run(host="0.0.0.0", port=a.puerto, threaded=True)


if __name__ == "__main__":
    main()
