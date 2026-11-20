#!/usr/bin/env python3
"""Calibracion de brujula onboard (ArduPilot). Log en /tmp/cal_mag.log. No arma."""
import time
from pymavlink import mavutil
L=open("/tmp/cal_mag.log","a",buffering=1)
def log(*a):
    s=time.strftime("%H:%M:%S ")+" ".join(str(x) for x in a); print(s); L.write(s+"\n")
m=mavutil.mavlink_connection("udpin:127.0.0.1:14551"); m.wait_heartbeat(timeout=10)
for _ in range(3):
    m.mav.command_long_send(m.target_system,m.target_component,mavutil.mavlink.MAV_CMD_DO_START_MAG_CAL,0,0,0,1,0,0,0,0)
    a=m.recv_match(type="COMMAND_ACK",blocking=True,timeout=3)
    if a and a.command==42424: log("ACK inicio:",a.result); break
last={}; done=set(); t_end=time.time()+300
while time.time()<t_end:
    x=m.recv_match(type=["MAG_CAL_PROGRESS","MAG_CAL_REPORT","STATUSTEXT"],blocking=True,timeout=1)
    if not x: continue
    t=x.get_type()
    if t=="STATUSTEXT" and "PreArm" not in x.text: log("FC:",x.text)
    if t=="MAG_CAL_PROGRESS":
        p=x.completion_pct
        if p//10!=last.get(x.compass_id,-1)//10: log("brujula %d: %d%%"%(x.compass_id,p)); last[x.compass_id]=p
    if t=="MAG_CAL_REPORT":
        log("REPORTE brujula %d: estado=%d fitness=%.1f ofs=(%.0f,%.0f,%.0f) diag=(%.2f,%.2f,%.2f) autosaved=%d"%(x.compass_id,x.cal_status,x.fitness,x.ofs_x,x.ofs_y,x.ofs_z,x.diag_x,x.diag_y,x.diag_z,x.autosaved))
        done.add(x.compass_id)
        if len(done)>=max(1,len(last)): log("FIN"); break
else: log("TIMEOUT 5 min")
