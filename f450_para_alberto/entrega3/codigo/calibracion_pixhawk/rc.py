import time
from pymavlink import mavutil
m=mavutil.mavlink_connection("udpin:127.0.0.1:14551"); m.wait_heartbeat(timeout=10)
def get(p):
    for _ in range(4):
        m.mav.param_request_read_send(m.target_system,m.target_component,p.encode(),-1)
        r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        while r and r.param_id!=p: r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        if r: return r.param_value
print({p:get(p) for p in ["FS_THR_ENABLE","FS_THR_VALUE","RC3_MIN","FLTMODE_CH","FS_OPTIONS","BATT_LOW_VOLT","BATT_FS_LOW_ACT","BATT_CRT_VOLT","BATT_FS_CRT_ACT","RC5_OPTION","RC7_OPTION","RC8_OPTION"]})
t=time.time(); seen={}
while time.time()-t<6:
    r=m.recv_match(type="RC_CHANNELS",blocking=True,timeout=1)
    if r:
        for c in range(1,9): seen.setdefault(c,set()).add(getattr(r,"chan%d_raw"%c))
        last=r
print("chancount",last.chancount,"rssi",last.rssi)
for c in range(1,9): print("CH%d"%c, sorted(seen[c])[:3], "...", sorted(seen[c])[-3:])
