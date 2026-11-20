#!/usr/bin/env python3
"""Calibracion de acelerometro de 6 posiciones por MAVLink (ArduPilot).
Detecta sola la posicion por la gravedad: cuando el dron queda quieto ~3 s en la
posicion pedida, confirma. No arma ni mueve motores. Log en /tmp/cal_acc.log"""
import time, math, sys
from pymavlink import mavutil
LOG=open("/tmp/cal_acc.log","a",buffering=1)
def log(*a):
    s=time.strftime("%H:%M:%S ")+" ".join(str(x) for x in a); print(s); LOG.write(s+"\n")
POS={1:("NIVELADO (derecho, plano)",(0,0,-1)),2:("sobre su lado IZQUIERDO",(0,1,0)),3:("sobre su lado DERECHO",(0,-1,0)),
     4:("NARIZ ABAJO (vertical)",(-1,0,0)),5:("NARIZ ARRIBA (vertical)",(1,0,0)),6:("BOCA ABAJO",(0,0,1))}
m=mavutil.mavlink_connection("udpin:127.0.0.1:14551")
m.wait_heartbeat(timeout=10); log("conectado sys",m.target_system)
m.mav.command_long_send(m.target_system,m.target_component,241,0,0,0,0,0,1,0,0)  # accel 6 pos
pedido=None; quieto=0; hist=[]; enviado=False; t_end=time.time()+600
while time.time()<t_end:
    x=m.recv_match(blocking=True,timeout=1)
    if not x: continue
    t=x.get_type()
    if t=="STATUSTEXT": log("FC:",x.text)
    if t=="COMMAND_ACK" and x.command==241: log("ACK inicio:",x.result)
    if t=="COMMAND_LONG" and x.command==42429:
        p=int(x.param1)
        if p in POS:
            if p!=pedido: log(">>> PON EL DRON",POS[p][0]); pedido=p; enviado=False; hist=[]
        elif p==16777215: log("RESULTADO: EXITO"); break
        elif p==16777216: log("RESULTADO: FALLO"); break
    if t in("SCALED_IMU","RAW_IMU") and pedido and not enviado:
        a=(x.xacc/1000,x.yacc/1000,x.zacc/1000); n=math.sqrt(sum(v*v for v in a)) or 1
        g=tuple(v/n for v in a); obj=POS[pedido][1]
        cos=sum(g[i]*obj[i] for i in range(3))  # lectura esperada en reposo
        hist.append((time.time(),cos,a)); hist=[h for h in hist if time.time()-h[0]<3]
        span=max(abs(hist[-1][2][i]-h[2][i]) for h in hist for i in range(3))
        if cos>0.9 and span<0.08 and hist[-1][0]-hist[0][0]>2.5:
            log("posicion OK (cos=%.2f), confirmando"%cos)
            m.mav.command_long_send(m.target_system,m.target_component,42429,0,pedido,0,0,0,0,0,0); enviado=True
else: log("TIMEOUT 10 min")
