"""Lee los rosbag2 (sqlite3) de Vicon y guarda un .npz por vuelo.
Uso: python3 -I leer_bags.py <carpeta_bags> <carpeta_salida>"""
import sqlite3, struct, sys, os, glob
import numpy as np

def parse_pose(b):
    # CDR: 4 bytes encapsulacion; luego stamp(sec,nsec), frame_id(string), pose (7 doubles alineados a 8)
    o = 4
    sec, nsec = struct.unpack_from('<iI', b, o); o += 8
    n = struct.unpack_from('<I', b, o)[0]; o += 4 + n
    o = 4 + ((o - 4 + 7) // 8) * 8
    v = struct.unpack_from('<7d', b, o)
    return sec + nsec * 1e-9, v

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(dst, exist_ok=True)
for d in sorted(glob.glob(os.path.join(src, 'rosbag2_*'))):
    db = glob.glob(os.path.join(d, '*.db3'))[0]
    con = sqlite3.connect(db)
    topics = dict(con.execute('select id,name from topics'))
    out = {}
    for tid, name in topics.items():
        rows = con.execute('select timestamp,data from messages where topic_id=? order by timestamp', (tid,)).fetchall()
        t = np.array([r[0] * 1e-9 for r in rows])
        P = np.array([parse_pose(r[1])[1] for r in rows])
        key = 'dron' if 'dron' in name else 'base'
        out[key + '_t'] = t
        out[key + '_p'] = P
    con.close()
    nombre = os.path.basename(d)
    np.savez(os.path.join(dst, nombre + '.npz'), **out)
    for k in ('dron', 'base'):
        p = out[k + '_p']
        print(nombre, k, len(p), 'min', p[:, :3].min(0).round(3), 'max', p[:, :3].max(0).round(3))
