#!/usr/bin/env python3
"""
Pagina de video para las pruebas de banco: http://10.42.0.1:8000 (Wi-Fi) o
http://192.168.137.242:8000 (cable). La arranca pruebas_banco.sh al empezar y queda
abierta toda la sesion, haya o no una prueba corriendo.

No abre la camara: muestra el ultimo cuadro que con_video.py deja en
/dev/shm/video_banco.jpg (la camara solo la puede usar un proceso, la prueba).
Si el cuadro tiene mas de 1 s, la pagina avisa que no hay prueba en curso.

Uso: python3 visor_video.py [--puerto 8000] [--archivo /dev/shm/video_banco.jpg]
"""
import argparse
import json
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGINA = b"""<!doctype html><html><head><meta charset="utf-8"><title>Camara F450</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{margin:0;background:#111;color:#ddd;font-family:sans-serif;text-align:center}
#e{padding:8px;font-size:18px;font-weight:bold}.on{background:#174;color:#fff}.off{background:#733;color:#fff}
img{width:100%;max-width:1280px}</style></head><body>
<div id="e" class="off">Conectando...</div><img id="v" src="/stream">
<script>
async function estado(){
  try{const r=await fetch('/estado',{cache:'no-store'});const j=await r.json();
    const e=document.getElementById('e');
    if(j.en_curso){e.textContent='Prueba en curso';e.className='on';}
    else{e.textContent=j.edad===null?'Todavia no corre ninguna prueba: presiona Enter en la terminal':
      'Sin prueba en curso (ultimo cuadro hace '+Math.round(j.edad)+' s). Presiona Enter en la terminal para la siguiente.';e.className='off';}
  }catch(x){document.getElementById('e').textContent='Sin conexion con la Pi';}
}
setInterval(estado,1000);estado();
document.getElementById('v').onerror=function(){setTimeout(()=>{this.src='/stream?'+Date.now()},1000)};
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--puerto", type=int, default=8000)
    ap.add_argument("--archivo", default="/dev/shm/video_banco.jpg")
    a = ap.parse_args()

    def leer():
        try:
            st = os.stat(a.archivo)
            with open(a.archivo, "rb") as f:
                return f.read(), time.time() - st.st_mtime
        except OSError:
            return None, None

    class Manejador(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path.startswith("/stream"):
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=cuadro")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                ult = None
                try:
                    while True:
                        j, _ = leer()
                        if j and j != ult:
                            ult = j
                            self.wfile.write(b"--cuadro\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                        time.sleep(0.08)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
            elif self.path.startswith("/estado"):
                _, edad = leer()
                cuerpo = json.dumps({"en_curso": edad is not None and edad < 1.0, "edad": edad}).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(cuerpo)
            else:
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.end_headers()
                self.wfile.write(PAGINA)

        def log_message(self, *x):
            pass

    srv = ThreadingHTTPServer(("0.0.0.0", a.puerto), Manejador)
    srv.daemon_threads = True
    print(f"Visor de video en http://10.42.0.1:{a.puerto} (Wi-Fi) y http://192.168.137.242:{a.puerto} (cable)",
          flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
