#!/usr/bin/env python3
"""Prueba del lanzador del dron real (real/aterrizaje_real.py) sin hardware.

Sustituye la camara (EntradasPi), el enlace (Vehiculo) y el control (Aterrizaje) por
objetos de prueba y revisa que:
  1. ninguna opcion de solo simulacion se pueda activar: completa, abreviada (argparse
     acepta prefijos unicos, p. ej. --pert) o con '=';
  2. sin esas opciones arranca, con OBSERVAR por defecto y VOLAR solo con --volar;
  3. los valores de control que recibe Aterrizaje son los mismos que da aterrizaje_pd_ff.py
     con la salida actitud (el lanzador no cambia valores por defecto);
  4. la consola se copia a <logdir>/consola_<fecha>.txt.

Uso: /usr/bin/python3 tools/probar_lanzador_real.py
"""
import contextlib
import glob
import io
import os
import sys
import tempfile

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(RAIZ, "real"))
sys.path.insert(0, os.path.join(RAIZ, "scripts"))

import aterrizaje_pd_ff as apf      # noqa: E402
import aterrizaje_real as ar        # noqa: E402

recibido = {}


class EntradasFalsas:
    def __init__(self, cfg):
        pass

    @staticmethod
    def t_sim():
        return 0.0

    def verdad(self):
        return None

    def latencia(self):
        return 0.03, 0.04

    def cerrar(self):
        pass


class VehiculoFalso:
    def __init__(self, url, reloj, baud=0, fuente_z="auto", ruido=None, retraso=None):
        self.ruido, self.retraso, self.perturbacion = ruido, retraso, None
        recibido["mav"], recibido["fuente_z"] = url, fuente_z

    def cerrar(self):
        pass


class AterrizajeFalso:
    def __init__(self, a, ent, veh):
        recibido["a"] = a

    def correr(self):
        print("control (prueba)")


ar.EntradasPi = EntradasFalsas
apf.Vehiculo = VehiculoFalso
apf.Aterrizaje = AterrizajeFalso


def lanzar(args, logdir):
    recibido.clear()
    sys.argv = ["aterrizaje_real.py", "--logdir", logdir] + args
    salida = io.StringIO()
    try:
        with contextlib.redirect_stdout(salida), contextlib.redirect_stderr(io.StringIO()):
            ar.main()
    except SystemExit as e:
        return str(e.code)
    finally:
        sys.stdout = sys.__stdout__
    return None


def main():
    fallas = []
    tmp = tempfile.mkdtemp(prefix="lanzador_")
    rechazar = [
        ["--ruido-f450"], ["--retraso-f450"], ["--perdida-f450"], ["--perturbacion-f450"],
        ["--perdida-det", "0.05"], ["--perdida-det=0.5"], ["--rafaga-det", "3"],
        ["--modelo", "f450"], ["--modelo=f450"], ["--world", "plataforma_f450"],
        ["--topic", "/downcam/image"[:-1]], ["--z-plat", "0.5"], ["--plat-xy", "1", "0"],
        # abreviadas (argparse las acepta si el prefijo es unico)
        ["--pert"], ["--ruido"], ["--retr"], ["--perdida-f"], ["--mode", "f450"], ["--z-pl", "1"],
        # mezcladas con --volar
        ["--volar", "--perturbacion-f450"], ["--volar", "--ruido-f450", "--retraso-f450"],
    ]
    for args in rechazar:
        msg = lanzar(args, tmp)
        if not msg or "solo para la simulacion" not in msg:
            fallas.append(f"no rechazo {args}: {msg!r}")
        elif "a" in recibido:
            fallas.append(f"{args}: llego al control")
    # ambiguas: argparse termina con error (codigo 2) antes de llegar al control
    for args in (["--perdida"], ["--r"], ["--mod", "f450"]):
        msg = lanzar(args, tmp)
        if "a" in recibido:
            fallas.append(f"{args}: llego al control")

    # arranque normal: observar por defecto, volar solo con --volar
    for args, observar in (([], True), (["--volar"], False), (["--etiqueta", "banco"], True)):
        msg = lanzar(args, tmp)
        a = recibido.get("a")
        if msg is not None or a is None:
            fallas.append(f"{args}: no arranco ({msg!r})")
            continue
        if a.solo_observar != observar:
            fallas.append(f"{args}: solo_observar {a.solo_observar}, esperado {observar}")
        for d in ar.SOLO_SIMULACION:
            ref = getattr(apf.argumentos([]), d)
            if getattr(a, d) != ref:
                fallas.append(f"{args}: {d} = {getattr(a, d)!r} (defecto {ref!r})")

    # valores de control: los del script de simulacion con salida actitud y --sync
    lanzar([], tmp)
    a = recibido["a"]
    ref = apf.argumentos(["--salida", "actitud", "--sync"])
    propios = {"mav", "baud", "lado_grande", "lado_chico", "preferir", "fuente_z", "logdir",
               "tasa_min", "solo_observar"}
    for k, v in vars(ref).items():
        if k in propios:
            continue
        if getattr(a, k) != v:
            fallas.append(f"defecto distinto: {k} = {getattr(a, k)!r} (simulacion {v!r})")
    print("Valores que pone config_dron.json: " + ", ".join(
        f"{k}={getattr(a, k)!r}" for k in sorted(propios - {"logdir", "solo_observar"})))

    # consola copiada a archivo
    cons = sorted(glob.glob(os.path.join(tmp, "consola_*.txt")))
    if not cons or "control (prueba)" not in open(cons[-1]).read():
        fallas.append("no se escribio la consola en logdir")

    print(f"{len(rechazar)} combinaciones de opciones de simulacion probadas; consola en {tmp}")
    if fallas:
        print("FALLAS:")
        for f in fallas:
            print("  -", f)
        sys.exit(1)
    print("OK: ninguna opcion de simulacion se activa y los valores de control son los de la "
          "simulacion.")


if __name__ == "__main__":
    main()
