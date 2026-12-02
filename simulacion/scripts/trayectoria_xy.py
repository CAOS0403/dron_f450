#!/usr/bin/env python3
r"""
Trayectoria horizontal de la plataforma: zigzag simetrico.

No depende de Gazebo: la usan oscilar_plataforma.py (Gazebo), tools/prueba_offline.py
(mundo sintetico) y tools/exportar_zigzag.py (vertices y perfil para la plataforma real).

Forma (vista desde arriba, eje de avance = X; --xy-angulo lo gira):

  modo 'trenza' (por defecto; la version simetrica del boceto del 8 nov 2026):
      ida:    zigzag de --xy-tramos diagonales de x = -L/2 a x = +L/2
      vuelta: el mismo zigzag reflejado en y (y -> -y), de +L/2 a -L/2
      los extremos se cierran con un tramo recto en y, igual en los dos lados.
      Ida y vuelta se cruzan a la mitad de cada diagonal: una cadena de rombos
      simetrica respecto a los ejes X y Y.

        +W/2  *-----*-----*-----*-----*    (vertices arriba: x = -L/2, -L/4, 0, L/4, L/2)
              |\   / \   / \   / \   /|
              | \ /   \ /   \ /   \ / |    ida:    * arriba en -L/2, 0, +L/2
              |  X     X     X     X  |    vuelta: * arriba en -L/4, +L/4
              | / \   / \   / \   / \ |    X = cruce de ida y vuelta (y = 0)
              |/   \ /   \ /   \ /   \|
        -W/2  *-----*-----*-----*-----*    (los "-----" no se recorren: solo marcan la fila)
             -L/2         0          +L/2

  modo 'ida_vuelta': recorre el zigzag de ida y regresa por el mismo camino.

Perfil de velocidad (fisicamente realizable con motores a pasos o servos):
  cada tramo es recto y sigue un trapecio de velocidad (acelera a --xy-acel hasta
  --xy-vel, crucero, frena) y la plataforma se DETIENE en cada vertice: la
  direccion solo cambia con velocidad cero, la aceleracion es acotada y no hay
  saltos de posicion ni de velocidad. Con --xy-pausa se queda quieta ese tiempo
  en cada vertice.

Arranque: desde el centro (posicion de reposo de las juntas) va en un tramo recto
al vertice del circuito mas cercano y desde ahi recorre el circuito sin fin.
"""
import math

MODOS = ("trenza", "ida_vuelta")


def trapecio(d, v, a):
    """Duracion y funcion s(t) -> (s, v, a) de un tramo de longitud d que arranca y
    termina en reposo con velocidad maxima v y aceleracion a."""
    if d <= 1e-12:
        return 0.0, lambda t: (0.0, 0.0, 0.0)
    if d >= v * v / a:                       # trapecio: llega a v
        ta = v / a
        T = d / v + ta
        def s(t):
            if t <= 0:
                return 0.0, 0.0, 0.0
            if t < ta:
                return 0.5 * a * t * t, a * t, a
            if t < T - ta:
                return 0.5 * a * ta * ta + v * (t - ta), v, 0.0
            if t < T:
                r = T - t
                return d - 0.5 * a * r * r, a * r, -a
            return d, 0.0, 0.0
        return T, s
    vp = math.sqrt(a * d)                     # triangulo: no llega a v
    ta = vp / a
    T = 2 * ta
    def s(t):
        if t <= 0:
            return 0.0, 0.0, 0.0
        if t < ta:
            return 0.5 * a * t * t, a * t, a
        if t < T:
            r = T - t
            return d - 0.5 * a * r * r, a * r, -a
        return d, 0.0, 0.0
    return T, s


class TrayectoriaXY:
    """Zigzag simetrico. llamar(t) -> (x, y, vx, vy, ax, ay) en el marco del mundo de
    Gazebo [m, m/s, m/s^2] (x = Este, y = Norte), relativo a la posicion de reposo."""

    def __init__(self, largo=1.60, ancho=0.90, tramos=4, vel=0.10, acel=0.25, angulo=0.0,
                 modo="trenza", pausa=0.0, retraso=0.0, inicio=(0.0, 0.0)):
        if modo not in MODOS:
            raise ValueError(modo)
        if tramos < 1:
            raise ValueError("tramos >= 1")
        self.largo, self.ancho, self.tramos = largo, ancho, int(tramos)
        self.vel, self.acel, self.angulo, self.modo = vel, acel, angulo, modo
        self.pausa, self.retraso = pausa, retraso
        ca, sa = math.cos(math.radians(angulo)), math.sin(math.radians(angulo))
        self._rot = (ca, sa)
        L, W, N = largo, ancho, self.tramos
        ida = [(-L / 2 + k * L / N, (W / 2) * (1 if k % 2 == 0 else -1)) for k in range(N + 1)]
        if modo == "trenza":
            vuelta = [(x, -y) for x, y in reversed(ida)]
            ciclo = ida + vuelta                 # cierra solo: vuelta[-1] -> ida[0] es recto en y
        else:
            ciclo = ida + list(reversed(ida[1:-1]))
        self.ciclo = [self._girar(p) for p in ciclo]
        # empieza en el vertice mas cercano a 'inicio'
        k0 = min(range(len(self.ciclo)),
                 key=lambda k: (self.ciclo[k][0] - inicio[0]) ** 2 + (self.ciclo[k][1] - inicio[1]) ** 2)
        self.ciclo = self.ciclo[k0:] + self.ciclo[:k0]
        self.inicio = tuple(inicio)
        self.entrada = self._tramo(self.inicio, self.ciclo[0])
        n = len(self.ciclo)
        self.tramos_ciclo = [self._tramo(self.ciclo[k], self.ciclo[(k + 1) % n]) for k in range(n)]
        self.periodo = sum(tr[2] + self.pausa for tr in self.tramos_ciclo)
        self.t_entrada = self.entrada[2] + self.pausa

    def _girar(self, p):
        ca, sa = self._rot
        return (ca * p[0] - sa * p[1], sa * p[0] + ca * p[1])

    def _tramo(self, p0, p1):
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        d = math.hypot(dx, dy)
        T, s = trapecio(d, self.vel, self.acel)
        u = (dx / d, dy / d) if d > 1e-12 else (0.0, 0.0)
        return p0, u, T, s

    @staticmethod
    def _en_tramo(tr, t):
        p0, u, T, s = tr
        sv, vv, av = s(min(t, T))
        if t >= T:
            vv = av = 0.0
        return (p0[0] + u[0] * sv, p0[1] + u[1] * sv, u[0] * vv, u[1] * vv, u[0] * av, u[1] * av)

    def __call__(self, t):
        t = t - self.retraso
        if t <= 0:
            return (self.inicio[0], self.inicio[1], 0.0, 0.0, 0.0, 0.0)
        if t < self.t_entrada:
            return self._en_tramo(self.entrada, t)
        t = (t - self.t_entrada) % self.periodo if self.periodo > 0 else 0.0
        for tr in self.tramos_ciclo:
            dur = tr[2] + self.pausa
            if t < dur:
                return self._en_tramo(tr, t)
            t -= dur
        return self._en_tramo(self.tramos_ciclo[-1], self.tramos_ciclo[-1][2])

    def extension(self):
        """Mayor |x| y |y| del recorrido (incluye la entrada) [m]."""
        pts = self.ciclo + [self.inicio]
        return max(abs(p[0]) for p in pts), max(abs(p[1]) for p in pts)

    def longitud_ciclo(self):
        n = len(self.ciclo)
        return sum(math.hypot(self.ciclo[(k + 1) % n][0] - self.ciclo[k][0],
                              self.ciclo[(k + 1) % n][1] - self.ciclo[k][1]) for k in range(n))

    def descripcion(self):
        return (f"zigzag {self.modo}: {self.largo * 100:.0f} x {self.ancho * 100:.0f} cm, "
                f"{self.tramos} diagonales por lado, v {self.vel:.2f} m/s, a {self.acel:.2f} m/s^2, "
                f"angulo {self.angulo:.0f} grados, ciclo {self.longitud_ciclo():.2f} m en "
                f"{self.periodo:.1f} s")


def agregar_argumentos(ap):
    """Opciones --xy-* (las comparten oscilar_plataforma.py y tools/prueba_offline.py)."""
    g = ap.add_argument_group("movimiento horizontal (X-Y)")
    g.add_argument("--xy", choices=("ninguno", "zigzag"), default="ninguno",
                   help="movimiento horizontal de la plataforma (por defecto ninguno)")
    g.add_argument("--xy-modo", choices=MODOS, default="trenza",
                   help="trenza: ida en zigzag y vuelta reflejada (simetrico, el boceto); "
                        "ida_vuelta: ida y regreso por el mismo zigzag")
    g.add_argument("--xy-largo", type=float, default=1.60,
                   help="largo del zigzag en X [m] (recuadro del boceto de ~2 m)")
    g.add_argument("--xy-ancho", type=float, default=0.90, help="ancho del zigzag en Y (pico a pico) [m]")
    g.add_argument("--xy-tramos", type=int, default=4, help="diagonales por lado")
    g.add_argument("--xy-vel", type=float, default=0.10, help="velocidad de crucero [m/s]")
    g.add_argument("--xy-acel", type=float, default=0.25, help="aceleracion de arranque y frenado [m/s^2]")
    g.add_argument("--xy-angulo", type=float, default=0.0,
                   help="direccion de avance [grados desde +X de Gazebo (Este) hacia +Y (Norte)]")
    g.add_argument("--xy-pausa", type=float, default=0.0, help="tiempo quieta en cada vertice [s]")
    g.add_argument("--xy-retraso", type=float, default=0.0,
                   help="s simulados quieta en el centro antes de empezar a moverse")
    return g


def crear_trayectoria(args):
    """TrayectoriaXY de los argumentos --xy-*, o None si --xy ninguno."""
    if getattr(args, "xy", "ninguno") == "ninguno":
        return None
    return TrayectoriaXY(largo=args.xy_largo, ancho=args.xy_ancho, tramos=args.xy_tramos,
                         vel=args.xy_vel, acel=args.xy_acel, angulo=args.xy_angulo,
                         modo=args.xy_modo, pausa=args.xy_pausa, retraso=args.xy_retraso)


if __name__ == "__main__":
    tr = TrayectoriaXY()
    print(tr.descripcion())
    for k, p in enumerate(tr.ciclo):
        print(f"  vertice {k}: x {p[0]:+.3f}  y {p[1]:+.3f}")
