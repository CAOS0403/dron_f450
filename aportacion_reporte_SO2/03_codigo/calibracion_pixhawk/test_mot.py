#!/usr/bin/env python3
"""Prueba de motores SIN HELICES. uso: test_mot.py todos PCT SEG | test_mot.py uno PCT SEG"""
import sys,time
from pymavlink import mavutil
modo=sys.argv[1]; pct=float(sys.argv[2]); seg=float(sys.argv[3])
assert pct<=20, "max 20% sin helices"
m=mavutil.mavlink_connection("udpin:127.0.0.1:14551"); m.wait_heartbeat(timeout=10)
def cmd(inst,cnt):
    m.mav.command_long_send(m.target_system,m.target_component,209,0,inst,0,pct,seg,cnt,0,0)
    t=time.time()
    while time.time()-t<3:
        x=m.recv_match(type=["COMMAND_ACK","STATUSTEXT"],blocking=True,timeout=1)
        if x and x.get_type()=="STATUSTEXT" and "PreArm" not in x.text: print("FC:",x.text)
        if x and x.get_type()=="COMMAND_ACK" and x.command==209: print("ACK",x.result); return x.result
if modo=="todos": cmd(1,4); time.sleep(seg+0.5)
else:
    for k,n in enumerate("ABCD",1):
        print("motor",n); r=cmd(k,1); time.sleep(seg+1)
