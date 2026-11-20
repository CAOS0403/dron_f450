import sys,time,math,statistics as st
from pymavlink import mavutil
m=mavutil.mavlink_connection("udpin:127.0.0.1:14551"); m.wait_heartbeat(timeout=10)
def get(p):
    for _ in range(4):
        m.mav.param_request_read_send(m.target_system,m.target_component,p.encode(),-1)
        r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        while r and r.param_id!=p: r=m.recv_match(type="PARAM_VALUE",blocking=True,timeout=1)
        if r: return r.param_value
def att(n=40):
    R=[];P=[]
    while len(R)<n:
        a=m.recv_match(type="ATTITUDE",blocking=True,timeout=2)
        if a: R.append(math.degrees(a.roll)); P.append(math.degrees(a.pitch))
    return st.mean(R),st.mean(P),max(R)-min(R)
print("ANTES: roll %.2f pitch %.2f (ruido %.2f)  AHRS_TRIM_X %.2f° Y %.2f°"%(*att(),math.degrees(get("AHRS_TRIM_X")),math.degrees(get("AHRS_TRIM_Y"))))
if len(sys.argv)>1 and sys.argv[1]=="nivelar":
    m.mav.command_long_send(m.target_system,m.target_component,241,0,0,0,0,0,2,0,0)
    t=time.time()
    while time.time()-t<15:
        x=m.recv_match(type=["COMMAND_ACK","STATUSTEXT"],blocking=True,timeout=1)
        if not x: continue
        if x.get_type()=="STATUSTEXT" and "PreArm" not in x.text: print("FC:",x.text)
        if x.get_type()=="COMMAND_ACK" and x.command==241: print("ACK",x.result); break
    time.sleep(3)
    print("DESPUES: roll %.2f pitch %.2f (ruido %.2f)  AHRS_TRIM_X %.2f° Y %.2f°"%(*att(),math.degrees(get("AHRS_TRIM_X")),math.degrees(get("AHRS_TRIM_Y"))))
