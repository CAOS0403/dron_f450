#!/usr/bin/env python3
"""
prueba_camara.py del paquete (sin modificarlo) con:
  - config_f450.json por defecto,
  - video en http://10.42.0.1:8000 mientras corre (--sin-video lo apaga),
  - --anillo: detector con el anillo 10-17 (real/detector_anillo.py).
Las demas opciones son las de prueba_camara.py (--segundos, --mav, --guardar).
"""
import argparse
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "scripts"))


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default=os.path.join(AQUI, "config_f450.json"))
    pre.add_argument("--anillo", action="store_true")
    pre.add_argument("--sin-video", action="store_true")
    pre.add_argument("--puerto-video", type=int, default=8000)
    propios, resto = pre.parse_known_args()

    import prueba_camara
    from entradas_pi import cargar_config

    if propios.anillo:
        from detector_anillo import DetectorAnillo
        ruta = cargar_config(propios.config)["pad"].get("anillo_layout")
        ruta = ruta if os.path.isabs(ruta) else os.path.join(AQUI, ruta)
        prueba_camara.DetectorPad = lambda *a, **k: DetectorAnillo(*a, layout_ruta=ruta, **k)
        print(f"DETECTOR: IDs 1, 2 y anillo 10-17 con {ruta}")
    if not propios.sin_video:
        import video_f450
        video = video_f450.arrancar(propios.puerto_video)
        if video is not None:
            from entradas_pi import cargar_config as _cc, geometria as _geo
            video.poner_nariz(_geo(_cc(propios.config))[0])
            prueba_camara.DetectorPad = video_f450.con_video(prueba_camara.DetectorPad, video)
            video.modo = "PRUEBA DE CAMARA (no manda nada)"
            sys.stdout = video_f450.SalidaConEstado(video, sys.stdout)

    # conteo propio (20 nov): la tasa de prueba_camara.py promedia los 60 s, aunque el pad
    # solo este a la vista una parte; aqui se cuenta tambien solo en los segundos con pad
    import time
    cuenta = {"seg": {}, "tipo": {}}
    BLOQUE = 0.5                                          # s
    fab = prueba_camara.DetectorPad

    def contar(*a, **k):
        det = fab(*a, **k)
        orig = det.detectar

        def detectar(gris):
            dets = orig(gris)
            seg = int(time.monotonic() / BLOQUE)
            c = cuenta["seg"].setdefault(seg, [0, 0])
            c[0] += 1
            if dets:
                c[1] += 1
                d = dets[0]
                tipo = "combinada (anillo)" if d.get("ids_usados") else f"ID {d['id']} solo"
                cuenta["tipo"][tipo] = cuenta["tipo"].get(tipo, 0) + 1
            return dets
        det.detectar = detectar
        return det
    prueba_camara.DetectorPad = contar

    sys.argv = [os.path.join(AQUI, "prueba_camara.py"), "--config", propios.config] + resto
    try:
        prueba_camara.main()
    finally:
        segs = sorted(cuenta["seg"].items())[1:-1]          # sin el primer y ultimo bloque (parciales)
        con = [(n, d) for _, (n, d) in segs if d > 0]
        if segs:
            print(f"Pad a la vista:  {len(con) * BLOQUE:.1f} de {len(segs) * BLOQUE:.1f} s")
        if con:
            n, d = sum(x[0] for x in con), sum(x[1] for x in con)
            hz = d / (len(con) * BLOQUE)
            print(f"  mientras se ve: {hz:5.1f} detecciones/s, {100.0 * d / n:5.1f} % de los cuadros "
                  f"[{'OK' if hz >= 25 else 'NO'} >= 25 Hz]")
        if cuenta["tipo"]:
            print("  tipo de deteccion: " + ", ".join(f"{k} {v}" for k, v in sorted(cuenta["tipo"].items())))


if __name__ == "__main__":
    main()
