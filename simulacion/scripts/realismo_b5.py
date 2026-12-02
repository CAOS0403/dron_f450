#!/usr/bin/env python3
"""Modelos de realismo recalibrados con los vuelos del F450 del 23-24 nov 2026 (campana B5).

SOLO SIMULACION. No cambia aterrizaje_pd_ff.py (que es byte a byte el de la Pi): reconfigura sus
clases de solo simulacion (RetrasoMAVLink, PerturbacionActitud, RuidoAltura, PerdidaDeteccion) y
agrega el retardo vertical extra. Lo usan scripts/aterrizaje_sim_f450.py (Gazebo) y
tools/prueba_offline.py (--realismo b5). Medicion: COMPARACION_REAL_SIM.md y
resultados_offline/recalibracion_b5.md (valores anteriores y nuevos).

| Modelo | B4 (antes) | B5 (vuelos 120-146, 604 s con el script mandando) |
|---|---|---|
| --retraso-f450 | retencion 0.10-0.30 s, 1.2 por s (banco 9 nov) | 0.10 por s, largo = picos medidos (mediana 0.23 s) |
| --perturbacion-f450 | sesgo 0.064, aleatoria 0.10 m/s^2, 1 s | sesgo 0.064, aleatoria 0.12 m/s^2, 0.2 s |
| retardo vertical extra (nuevo) | 0 | ver RETARDO_VERTICAL |
| --perdida-f450 | 5 % en rafagas de 2.2 cuadros | ver PERDIDA |
| --ruido-f450 | sin cambio (medido el 3 nov) | sin cambio |
| escala por marcador (nuevo, siempre con --realismo b5) | 1 % (lo que da Gazebo) | ID 2 -4.2 %, anillo -2.6 % y ruido (ESCALA_MARCADOR) |
"""
import collections
import functools

import numpy as np

# Picos de edad de la telemetria en las 60 retenciones > 50 ms de los vuelos 120-146 [s]
# (tools/analizar_vuelos_reales.py; percentiles 5..95 de la distribucion medida).
PICOS_RETENCION = np.array([0.055, 0.06, 0.07, 0.08, 0.095, 0.11, 0.13, 0.15, 0.17, 0.19, 0.21,
                            0.215, 0.22, 0.225, 0.23, 0.235, 0.24, 0.245, 0.25, 0.255, 0.265])
TASA_RETENCION = 0.10          # retenciones por segundo
PERTURBACION = dict(sesgo=0.064, sd=0.12, tau=0.2)   # sd calibrada en Gazebo (recalibracion_b5.md)
RETARDO_VERTICAL = 0.08        # s extra del empuje (vuelo 0.31 s contra Gazebo 0.23 s, receta igual)
PERDIDA = dict(frac=0.05, rafaga=2.2)
# Escala de la distancia segun el marcador que da la pose (ESTIMADO de los vuelos 133-146, no medido
# en banco): al cambiar de ID 1 a ID 2, h_cam cae 5.2 % (sd 5.0 %) en vuelo y 1.0 % en Gazebo; de ID 1
# al anillo, 3.2 % contra 0.6 %. Se toma el ID 1 como referencia (lado medido de 18 cm) y se agrega
# la diferencia (factor) y el ruido extra por cuadro (sd) que faltan en Gazebo.
ESCALA_MARCADOR = {"1": (1.0, 0.005), "2": (0.958, 0.0135), "anillo": (0.974, 0.023)}


class RetrasoVuelo:
    """Como RetrasoMAVLink, pero con la tasa y los largos de retencion medidos en vuelo."""

    def __init__(self, semilla=None, base=0.003):
        self.rng = np.random.default_rng(semilla)
        self.base = base
        self.fin = -1e9
        self.t_ant = None

    def liberar(self, t):
        dt = 0.02 if self.t_ant is None else min(max(t - self.t_ant, 0.0), 0.1)
        self.t_ant = t
        if t < self.fin:
            return self.fin
        if self.rng.random() < TASA_RETENCION * dt:
            self.fin = t + float(self.rng.choice(PICOS_RETENCION))
            return self.fin
        return t + self.base + abs(self.rng.normal(0.0, 0.001))


class EmpujeRetrasado:
    """Retrasa el empuje (tasa de ascenso) RETARDO_VERTICAL s con el reloj de la simulacion."""

    def __init__(self, retardo):
        self.retardo = retardo
        self.cola = collections.deque()
        self.ult = 0.5

    def filtrar(self, t, thrust):
        if t is None or self.retardo <= 0:
            return thrust
        self.cola.append((t, thrust))
        while self.cola and self.cola[0][0] <= t - self.retardo:
            self.ult = self.cola.popleft()[1]
        return self.ult


def envolver_detector(fabrica, semilla=None):
    """Detector cuyo punto_cv se escala segun ESCALA_MARCADOR (solo simulacion)."""
    rng = np.random.default_rng(semilla)

    def nueva(*args, **kw):
        det = fabrica(*args, **kw)
        detectar = det.detectar

        def detectar_b5(gris):
            out = detectar(gris)
            for d in out:
                i = str(d.get("id"))
                f, sd = ESCALA_MARCADOR.get("anillo" if i not in ("1", "2") else i)
                d["punto_cv"] = np.asarray(d["punto_cv"], float) * (f * (1.0 + sd * rng.standard_normal()))
            return out
        det.detectar = detectar_b5
        return det
    return nueva


def instalar(apf, semilla=None, vertical=True, nivel="b5", retardo_extra=0.0):
    """Reconfigura las clases de solo simulacion de aterrizaje_pd_ff (modulo apf).
    retardo_extra: s de retardo del empuje ADEMAS de RETARDO_VERTICAL (--retardo-vz-extra, B6; 0 = B5).
    semilla: entero; cada modelo usa semilla + k (corridas pareadas: misma semilla = mismos
    sorteos de ruido, retencion, perturbacion y perdida). nivel 'b4' = solo las semillas."""
    s = (lambda k: None if semilla is None else int(semilla) + k)
    apf.RuidoAltura = functools.partial(apf.RuidoAltura, semilla=s(1))
    if nivel == "b5":
        apf.RetrasoMAVLink = functools.partial(RetrasoVuelo, semilla=s(2))
        apf.PerturbacionActitud = functools.partial(apf.PerturbacionActitud, semilla=s(3), **PERTURBACION)
    else:
        apf.RetrasoMAVLink = functools.partial(apf.RetrasoMAVLink, semilla=s(2))
        apf.PerturbacionActitud = functools.partial(apf.PerturbacionActitud, semilla=s(3))
    retardo = (RETARDO_VERTICAL if nivel == "b5" else 0.0) + max(float(retardo_extra), 0.0)
    if vertical and retardo > 0:
        Veh = apf.Vehiculo
        enviar = Veh.enviar_actitud

        def enviar_actitud(self, roll, pitch, yaw, thrust):
            if not hasattr(self, "_empuje_b5"):
                self._empuje_b5 = EmpujeRetrasado(retardo)
            return enviar(self, roll, pitch, yaw, self._empuje_b5.filtrar(self.reloj(), thrust))
        Veh.enviar_actitud = enviar_actitud
    return dict(semilla_perdida=s(4), perdida=PERDIDA if nivel == "b5" else dict(frac=0.05, rafaga=2.2))


def texto(nivel="b5"):
    if nivel != "b5":
        return "Realismo B4 (modelos del 3-13 nov)."
    return (f"Realismo B5 (vuelos 23-24 nov): retencion de telemetria {TASA_RETENCION}/s (picos medidos), "
            f"perturbacion sesgo {PERTURBACION['sesgo']} / {PERTURBACION['sd']} m/s^2 / {PERTURBACION['tau']} s, "
            f"retardo vertical extra {RETARDO_VERTICAL} s, perdida {PERDIDA['frac']:.2f} en rafagas de "
            f"{PERDIDA['rafaga']} cuadros.")
