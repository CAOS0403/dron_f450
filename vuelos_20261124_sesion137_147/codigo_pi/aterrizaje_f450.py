#!/usr/bin/env python3
"""
Lanzador del control de la simulacion (aterrizaje_pd_ff.py) en el F450 con la configuracion
actual (19 nov 2026). Es una capa delgada sobre real/aterrizaje_real.py, que NO se modifica:

  - usa real/config_f450.json (config_dron.json + ID 2 medido + layout del anillo),
  - detector real/detector_anillo.py (IDs 1, 2 y anillo 10-17) POR DEFECTO desde el 23 nov 2026
    si la config tiene pad.anillo_layout; --sin-anillo deja exactamente el de la simulacion
    (IDs 1 y 2). El detector usado queda en la consola de logs_real/ y en la etiqueta de
    resumen.csv ("+anillo" o "sin-anillo").
  - los logs (CSV del intento, resumen.csv, consola) se guardan con flush/fsync periodico
    (real/registro_seguro.py): un corte de luz de la Pi pierde ~1 s y no el intento completo.

Todo lo demas (opciones, seguridad, logs en logs_real/) es el de aterrizaje_real.py:
  python3 real/aterrizaje_f450.py                      # observar con el anillo (no manda nada)
  python3 real/aterrizaje_f450.py --sin-anillo         # observar solo con IDs 1 y 2
  python3 real/aterrizaje_f450.py --volar [--sin-anillo] --etiqueta "osc 0.126"
  python3 real/aterrizaje_f450.py --volar --tiempo-real --etiqueta "osc 0.126 rt"
      modo en tiempo real (23 nov): sin periodo ni fase, ventana de contacto en cada ciclo
      (scripts/aterrizaje_tiempo_real.py; opciones --rt-*, ver --help)
Video (20 nov): mientras corre sirve la camara en http://10.42.0.1:8000 (como stream_vuelo),
con los marcadores y la fase; --sin-video lo apaga.
Normalmente se lanza con ~/dron_real/dron_real.sh (para el video y los otros scripts de control).
"""
import argparse
import os
import sys

AQUI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, AQUI)
sys.path.insert(0, os.path.join(os.path.dirname(AQUI), "scripts"))


def etiqueta_con(resto, sufijo):
    """Agrega `sufijo` a --etiqueta (o la crea) para que resumen.csv diga que detector se uso."""
    resto = list(resto)
    for i, x in enumerate(resto):
        if x == "--etiqueta" and i + 1 < len(resto):
            resto[i + 1] = f"{resto[i + 1]} {sufijo}".strip()
            return resto
        if x.startswith("--etiqueta="):
            resto[i] = f"{x} {sufijo}".rstrip()
            return resto
    return resto + ["--etiqueta", sufijo]


def main():
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--config", default=os.path.join(AQUI, "config_f450.json"))
    # 23 nov 2026: el anillo se usa POR DEFECTO si la config tiene pad.anillo_layout. Antes hacia
    # falta --anillo y los vuelos de las sesiones 116/119 corrieron sin el (solo IDs 1 y 2) sin que
    # quedara rastro en logs_real/. --anillo se acepta por compatibilidad.
    pre.add_argument("--anillo", action="store_true",
                     help="(por defecto) usar tambien el anillo de IDs 10-17 (real/detector_anillo.py)")
    pre.add_argument("--sin-anillo", action="store_true",
                     help="detector de la simulacion: solo IDs 1 y 2 (el anillo se ignora)")
    pre.add_argument("--layout", default=None, help="layout del pad (por defecto el de la config)")
    pre.add_argument("--sin-video", action="store_true", help="no servir el video MJPEG")
    pre.add_argument("--puerto-video", type=int, default=8000)
    propios, resto = pre.parse_known_args()
    if propios.anillo and propios.sin_anillo:
        raise SystemExit("--anillo y --sin-anillo a la vez.")

    import aterrizaje_pd_ff as apf
    import aterrizaje_tiempo_real
    import aterrizaje_real

    # 23 nov 2026: modo de aterrizaje en tiempo real (scripts/aterrizaje_tiempo_real.py, capa sobre
    # aterrizaje_pd_ff.py, que no cambia). Solo se activa con --tiempo-real o --sync-modo
    # tiempo_real; sin eso el control es exactamente el de antes (--sync-modo fase).
    aterrizaje_tiempo_real.instalar(apf)
    from entradas_pi import cargar_config
    import registro_seguro

    # logs con flush/fsync periodico: si la Pi se apaga en vuelo se pierde ~1 s, no todo el intento
    registro_seguro.instalar(apf, aterrizaje_real)

    cfg = cargar_config(propios.config)
    ruta = propios.layout or cfg["pad"].get("anillo_layout")
    usar_anillo = not propios.sin_anillo
    creados = []
    if usar_anillo:
        if not ruta:
            raise SystemExit("Anillo: falta pad.anillo_layout en la config (o --layout). "
                             "Para volar solo con IDs 1 y 2: --sin-anillo.")
        ruta = ruta if os.path.isabs(ruta) else os.path.join(AQUI, ruta)
        if not os.path.exists(ruta):
            raise SystemExit(f"Anillo: no existe el layout {ruta}. Para volar solo con IDs 1 y 2: --sin-anillo.")
        from detector_anillo import DetectorAnillo

        def fabrica(*args, **kw):
            d = DetectorAnillo(*args, layout_ruta=ruta, **kw)
            creados.append(d)
            return d

        apf.DetectorPad = fabrica           # Aterrizaje.__init__ lo crea con este nombre
        txt_det = f"DETECTOR: IDs 1, 2 y anillo 10-17 con {ruta}"
        resto = etiqueta_con(resto, "+anillo")
    else:
        txt_det = "DETECTOR: el de la simulacion (IDs 1 y 2; el anillo se ignora, --sin-anillo)"
        resto = etiqueta_con(resto, "sin-anillo")
    print(txt_det)

    def estadistica():
        return [f"Detector con anillo ({os.path.basename(ruta)}): pose combinada en "
                f"{d.n_combinada} cuadros, descartada en {d.n_rechazada}; ID 2 solo escalado en "
                f"{getattr(d, 'n_id2_corregida', 0)} (escala {getattr(d, 'escala_id2', 1.0):.3f})"
                for d in creados]

    # el detector y su estadistica tambien van a la consola de logs_real/ (antes solo a
    # /tmp/dron_real_vuelo.log, que se pierde al reiniciar la Pi)
    Consola = aterrizaje_real.Consola
    init_c, cerrar_c = Consola.__init__, Consola.cerrar

    def init(self, ruta_consola):
        init_c(self, ruta_consola)
        self.f.write(txt_det + "\n")

    def cerrar(self):
        try:
            for ln in estadistica():
                self.f.write(ln + "\n")
                sys.__stdout__.write(ln + "\n")
        except ValueError:
            pass
        cerrar_c(self)

    Consola.__init__, Consola.cerrar = init, cerrar

    if not propios.sin_video:
        import video_f450
        video = video_f450.arrancar(propios.puerto_video)
        if video is not None:
            from entradas_pi import geometria as _geo
            video.poner_nariz(_geo(cfg)[0])
            apf.DetectorPad = video_f450.con_video(apf.DetectorPad, video)
            sys.stdout = video_f450.SalidaConEstado(video, sys.stdout)

    sys.argv = [os.path.join(AQUI, "aterrizaje_real.py"), "--config", propios.config] + resto
    aterrizaje_real.main()


if __name__ == "__main__":
    main()
