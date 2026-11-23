#!/usr/bin/env python3
"""Genera los modelos de Gazebo del F450 a partir de los del Iris que ya funcionan:

  models/f450_base     <- ardupilot_gazebo/models/iris_with_standoffs  (estructura y motores)
  models/f450_downcam  <- models/iris_downcam de este paquete          (plugins y camara)
  worlds/plataforma_f450.sdf <- worlds/plataforma_oscilatoria.sdf

Uso (solo hace falta si se cambia un parametro de abajo; los modelos ya vienen generados):
  python3 tools/generar_modelo_f450.py --iris ~/ardupilot_gazebo/models/iris_with_standoffs

De donde sale cada numero  ([M] medido, [P] parametro del Pixhawk, [A] ajustado a los vuelos,
[E] estimado, PROVISIONAL):
  MASA 1.10 kg                [E] por componentes (marco 282 g, 4 motores A2212, 4 ESC, helices,
                                  Pixhawk, Pi 5, LiPo 3S 2200, camara, patas, cables). Coherente
                                  con 11 A a 10.5 V en hover. PESAR EL DRON y cambiarlo aqui.
  BRAZO 0.2275 m              [M] 46 cm entre ejes de motores opuestos (0.1609 m en x y en y).
  IXX = IYY 0.0150 kg m^2     [A] el lazo de actitud de ArduPilot con las ganancias reales [P]
                                  (ATC_ANG 4.5, ATC_RAT 0.135/0.135/0.0036, filtros de 20 Hz)
                                  reproduce la respuesta medida objetivo -> actitud (sesion 045:
                                  |H| 1.32 a 1.2 Hz, -89 grados a 3.1 Hz) con
                                  par por unidad de comando / inercia = 110 1/s^2 y un retraso de
                                  motor de 0.04 s. Con MASA y EMPUJE_HOVER eso da 0.0150
                                  (la estimacion por componentes daba 0.0115).
  IZZ 0.028 kg m^2            [E] misma proporcion Izz/Ixx que la estimacion por componentes.
  TAU_MOTOR 0.04 s            [A] ver IXX. Se logra con el lazo de velocidad del plugin:
                                  tau = inercia del rotor / (p_gain + amortiguamiento).
  PWM 1017-2021, hover 1705   [P][M] MOT_PWM_MIN/MAX; con MOT_THST_HOVER 0.5245, MOT_THST_EXPO
                                  0.65 y MOT_SPIN 0.15-0.95, ArduPilot manda 1705 us en hover
                                  (medido: 1712 us). El modelo flota justo a ese PWM, y su empuje
                                  es cuadratico desde PWM_MIN: misma pendiente que la curva que
                                  ArduPilot supone, asi que la autoridad de control coincide.
  ALT_PATAS 0.157, CAMARA 0.10 [M] lente a 0.057 m del pad con el dron apoyado; la separacion
                                  Pixhawk-lente (0.10) no esta medida con cinta.
  Camara: imagen ideal de 1440 x 990, focal 900 px; el script la convierte en la de la camara
  real con su calibracion (vision_pad.CamaraReal). Arriba de la imagen = cola.
"""
import argparse
import math
import os
import re

RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

MASA = 1.10
IXX = IYY = 0.0150
IZZ = 0.028
BRAZO_XY = 0.1609
ALT_PATAS = 0.157
PATA_XY = 0.12
CAM_BAJO = 0.10
TAU_MOTOR = 0.04
PWM_MIN, PWM_MAX, PWM_HOVER = 1017, 2021, 1704.6
M_IMU, M_ROTOR, IZZ_ROTOR = 0.15, 0.025, 0.000167604      # como en el Iris
AMORT_ROTOR = 0.0002
# helice del Iris (LiftDrag): empuje por rotor = 2 palas x 0.5 rho (r w)^2 A cla a0
K_EMPUJE = 2 * 0.5 * 1.2041 * 0.084**2 * 0.002 * 4.25 * 0.3     # N / (rad/s)^2
K_PAR = 2 * 0.5 * 1.2041 * 0.084**2 * 0.002 * 0.10 * 0.3 * 0.084  # N m / (rad/s)^2
FUENTE = (1440, 990, 900.0)


def derivados():
    w_hover = math.sqrt(MASA * 9.81 / 4 / K_EMPUJE)
    p_gain = IZZ_ROTOR / TAU_MOTOR - AMORT_ROTOR
    # regimen: p (w_c - w) = amort w + par aerodinamico
    w_cmd = ((p_gain + AMORT_ROTOR) * w_hover + K_PAR * w_hover**2) / p_gain
    mult = w_cmd / ((PWM_HOVER - PWM_MIN) / (PWM_MAX - PWM_MIN))
    return dict(w_hover=w_hover, p_gain=p_gain, mult=mult,
                base_m=MASA - M_IMU - 4 * M_ROTOR,
                base_ixx=IXX - 4 * M_ROTOR * BRAZO_XY**2,
                base_izz=IZZ - 4 * M_ROTOR * 2 * BRAZO_XY**2,
                hfov=2 * math.atan(FUENTE[0] / 2 / FUENTE[2]))


def cambiar(txt, viejo, nuevo, n=None):
    c = txt.count(viejo)
    if c == 0 or (n is not None and c != n):
        raise SystemExit(f"No encuentro lo esperado ({c} veces, esperaba {n}): {viejo!r}")
    return txt.replace(viejo, nuevo)


def bloque(txt, inicio, fin, nuevo):
    i = txt.index(inicio)
    j = txt.index(fin, i) + len(fin)
    return txt[:i] + nuevo + txt[j:]


def base(iris_dir, d):
    s = open(os.path.join(iris_dir, "model.sdf")).read()
    s = cambiar(s, "<model name='iris_with_standoffs'>", "<model name='f450_base'>", 1) \
        if "<model name='iris_with_standoffs'>" in s else \
        cambiar(s, '<model name="iris_with_standoffs">', '<model name="f450_base">', 1)
    # masa e inercia de base_link (el primer <inertial> del archivo)
    i = s.index("<inertial>")
    j = s.index("</inertial>", i) + len("</inertial>")
    s = s[:i] + f"""<inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>{d['base_m']:.4f}</mass>
        <inertia>
          <ixx>{d['base_ixx']:.5f}</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>{d['base_ixx']:.5f}</iyy>
          <iyz>0</iyz>
          <izz>{d['base_izz']:.5f}</izz>
        </inertia>
      </inertial>""" + s[j:]
    # colision del cuerpo: caja (la malla del Iris baja mas que las patas del F450)
    i = s.index("<collision name='base_collision'>")
    g0 = s.index("<geometry>", i)
    g1 = s.index("</geometry>", g0) + len("</geometry>")
    s = s[:g0] + "<geometry>\n          <box>\n            <size>0.20 0.20 0.06</size>\n" \
        "          </box>\n        </geometry>" + s[g1:]
    # visual del cuerpo: dos brazos en X y una placa
    i = s.index("<visual name='base_visual'>")
    j = s.index("</visual>", i) + len("</visual>")
    largo = 2 * math.hypot(BRAZO_XY, BRAZO_XY)
    vis = ""
    for nombre, yaw, color in (("brazo_a", 0.7853982, "0.8 0.1 0.1 1"), ("brazo_b", -0.7853982, "0.9 0.9 0.9 1")):
        vis += f"""<visual name='{nombre}'>
        <pose>0 0 0.01 0 0 {yaw}</pose>
        <geometry><box><size>{largo:.3f} 0.03 0.012</size></box></geometry>
        <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
      </visual>
      """
    vis += """<visual name='placa'>
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>0.13 0.13 0.05</size></box></geometry>
        <material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.15 0.15 0.15 1</diffuse></material>
      </visual>"""
    s = s[:i] + vis + s[j:]
    # patas: 4 colisiones + 4 visuales
    lp = ALT_PATAS - 0.03
    zc = -(0.03 + lp / 2)
    for viejo, sx, sy in (("0.123 0.22 -0.11", 1, 1), ("0.123 -0.22 -0.11", 1, -1),
                          ("-0.140 0.21 -0.11", -1, 1), ("-0.140 -0.21 -0.11", -1, -1)):
        s = cambiar(s, f"<pose>{viejo} 0 0 0</pose>",
                    f"<pose>{sx * PATA_XY:.3f} {sy * PATA_XY:.3f} {zc:.4f} 0 0 0</pose>", 2)
    s = cambiar(s, "<length>0.17</length>", f"<length>{lp:.3f}</length>", 8)
    # rotores (0: adelante derecha, 1: atras izquierda, 2: adelante izquierda, 3: atras derecha)
    b = BRAZO_XY
    for viejo, x, y in (("0.13 -0.22 0.023", b, -b), ("-0.13 0.2 0.023", -b, b),
                        ("0.13 0.22 0.023", b, b), ("-0.13 -0.2 0.023", -b, -b)):
        s = cambiar(s, f"<pose>{viejo} 0 0 0</pose>", f"<pose>{x:.4f} {y:.4f} 0.023 0 0 0</pose>", 1)
    s = cambiar(s, "<damping>0.004</damping>", f"<damping>{AMORT_ROTOR}</damping>", 4)
    nota = f"""<!-- F450 del proyecto. GENERADO por tools/generar_modelo_f450.py a partir de
     ardupilot_gazebo/models/iris_with_standoffs: no editar a mano.
     Masa total {MASA} kg (estimada, PROVISIONAL), Ixx = Iyy = {IXX}, Izz = {IZZ} kg m^2 (ajustadas a la
     respuesta de actitud medida en vuelo), motores a +-{BRAZO_XY} m, patas a {ALT_PATAS} m bajo base_link
     (= centro del Pixhawk). Las helices usan las mallas del Iris (model://iris_with_standoffs). -->
"""
    k = s.index("<model name")
    return s[:k] + nota + "  " + s[k:]


def downcam(d):
    s = open(os.path.join(RAIZ, "models", "iris_downcam", "model.sdf")).read()
    # quitar el bloque comentado de marcadores de depuracion (cientos de lineas)
    s = re.sub(r"\n\s*<!--\s*\n\s*visual markers for debugging.*?-->\s*\n\s*<!--\s*\n\s*<link name=\"rotor_0_blade_1_cp\">.*?-->\s*\n",
               "\n", s, count=1, flags=re.S)
    s = cambiar(s, '<model name="iris_downcam">', '<model name="f450_downcam">', 1)
    s = cambiar(s, "iris_with_standoffs", "f450_base")
    s = cambiar(s, "<multiplier>838</multiplier>", f"<multiplier>{d['mult']:.1f}</multiplier>", 2)
    s = cambiar(s, "<multiplier>-838</multiplier>", f"<multiplier>-{d['mult']:.1f}</multiplier>", 2)
    s = cambiar(s, "<servo_min>1100</servo_min>", f"<servo_min>{PWM_MIN}</servo_min>", 4)
    s = cambiar(s, "<servo_max>1900</servo_max>", f"<servo_max>{PWM_MAX}</servo_max>", 4)
    s = cambiar(s, "<p_gain>0.20</p_gain>", f"<p_gain>{d['p_gain']:.5f}</p_gain>", 4)
    # camara
    i = s.index("<!-- ===== Camara hacia abajo")
    j = s.index("-->", i) + 3
    s = s[:i] + f"""<!-- ===== Camara hacia abajo del F450 =====
         Gazebo dibuja una imagen IDEAL (sin distorsion) de {FUENTE[0]} x {FUENTE[1]} con focal {FUENTE[2]:.0f} px
         (HFOV {d['hfov']:.4f} rad), mas ancha que la de la camara real. Los scripts (opcion "modelo f450") la
         convierten en la imagen de la OV9281 real, 1280 x 800 con su distorsion
         (vision_pad.CamaraReal, calibracion de real/calib.json).
         Posicion: {CAM_BAJO} m bajo base_link; con las patas a {ALT_PATAS} m el lente queda a {ALT_PATAS - CAM_BAJO:.3f} m
         del pad al tocar (medido el 12 nov). Girada 180 grados: lo de ARRIBA de la imagen
         apunta a la COLA, como en el dron (cam_yaw 180).
         Si el RTF de Gazebo cae mucho, bajar update_rate a 30.
         Topicos: /downcam/image y /downcam/camera_info -->""" + s[j:]
    s = cambiar(s, "<pose>0 0 -0.145 0 1.5707963 0</pose>",
                f"<pose>0 0 -{CAM_BAJO} 0 1.5707963 3.14159265</pose>", 1)
    s = cambiar(s, "<horizontal_fov>1.0340</horizontal_fov>", f"<horizontal_fov>{d['hfov']:.4f}</horizontal_fov>", 1)
    s = cambiar(s, "<width>1280</width>", f"<width>{FUENTE[0]}</width>", 1)
    s = cambiar(s, "<height>800</height>", f"<height>{FUENTE[1]}</height>", 1)
    nota = f"""<!-- F450 con camara hacia abajo. GENERADO por tools/generar_modelo_f450.py a partir de
     models/iris_downcam: no editar a mano.
     Motores: PWM {PWM_MIN}-{PWM_MAX} (MOT_PWM_MIN/MAX reales), multiplicador {d['mult']:.1f} rad/s -> flota a
     {PWM_HOVER:.0f} us ({d['w_hover']:.0f} rad/s), como el dron real (1712 us). p_gain {d['p_gain']:.5f} con el
     amortiguamiento de {AMORT_ROTOR} de f450_base da un retraso de motor de {TAU_MOTOR} s.
     Usar con sitl/f450_sitl.parm (ganancias y motores del Pixhawk real). -->
"""
    k = s.index("<model name")
    return s[:k] + nota + "  " + s[k:]


def mundo():
    s = open(os.path.join(RAIZ, "worlds", "plataforma_oscilatoria.sdf")).read()
    s = cambiar(s, "<uri>model://iris_downcam</uri>", "<uri>model://f450_downcam</uri>", 1)
    s = cambiar(s, '<pose degrees="true">0 -1.5 0.195 0 0 90</pose>',
                f'<pose degrees="true">0 -1.5 {ALT_PATAS} 0 0 90</pose>', 1)
    return s


def config(nombre, desc):
    return f"""<?xml version="1.0"?>
<model>
  <name>{nombre}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--iris", default=os.path.expanduser("~/ardupilot_gazebo/models/iris_with_standoffs"))
    a = ap.parse_args()
    d = derivados()
    for carpeta, txt, desc in (("f450_base", base(a.iris, d), "Estructura del F450 del proyecto (generado)"),
                               ("f450_downcam", downcam(d), "F450 con ArduPilot y camara hacia abajo (generado)")):
        os.makedirs(os.path.join(RAIZ, "models", carpeta), exist_ok=True)
        open(os.path.join(RAIZ, "models", carpeta, "model.sdf"), "w").write(txt)
        open(os.path.join(RAIZ, "models", carpeta, "model.config"), "w").write(config(carpeta, desc))
    open(os.path.join(RAIZ, "worlds", "plataforma_f450.sdf"), "w").write(mundo())
    t_max = K_EMPUJE * (d["w_hover"] * ((PWM_MIN + 0.95 * (PWM_MAX - PWM_MIN)) - PWM_MIN) / (PWM_HOVER - PWM_MIN))**2
    print(f"base_link: {d['base_m']:.3f} kg, Ixx = Iyy = {d['base_ixx']:.5f}, Izz = {d['base_izz']:.5f}")
    print(f"hover: {d['w_hover']:.1f} rad/s a {PWM_HOVER:.0f} us; multiplicador {d['mult']:.1f}; p_gain {d['p_gain']:.5f}")
    print(f"empuje maximo por motor (MOT_SPIN_MAX): {t_max:.2f} N -> empuje/peso {4 * t_max / (MASA * 9.81):.2f}")
    print(f"par de alabeo por unidad de comando / Ixx = {2 * (MASA * 9.81 / 4 / 0.5245) * BRAZO_XY / IXX:.0f} 1/s^2 (ajuste: 110)")
    print(f"camara: HFOV {d['hfov']:.4f} rad, {FUENTE[0]} x {FUENTE[1]}")


if __name__ == "__main__":
    main()
