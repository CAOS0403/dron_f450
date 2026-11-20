import sys,time,json
from pymavlink import mavutil
m=mavutil.mavlink_connection("udpin:127.0.0.1:14552"); m.wait_heartbeat(timeout=10)
def get(p):
    for _ in range(4):
        m.mav.param_request_read_send(m.target_system,m.target_component,p.encode(),-1)
        r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        while r and r.param_id!=p: r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        if r: return r.param_value
pares=[(a.split("=")[0],float(a.split("=")[1])) for a in sys.argv[1:]]
bk={p:get(p) for p,_ in pares}
fn=time.strftime("/home/drones/calib_20261110/params_antes_%H%M%S.json"); json.dump(bk,open(fn,"w"),indent=1); print("backup",fn,bk)
for p,v in pares:
    m.mav.param_set_send(m.target_system,m.target_component,p.encode(),v,mavutil.mavlink.MAV_PARAM_TYPE_REAL32); time.sleep(0.3)
time.sleep(1); print("ahora",{p:get(p) for p,_ in pares})
