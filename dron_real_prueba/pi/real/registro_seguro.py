"""
Logs que sobreviven a un corte de luz de la Pi (23 nov 2026).

En el vuelo de la sesion 108 la Pi se apago en pleno vuelo y el CSV del intento quedo con 0 bytes:
csv.writer escribe en un bufer de 8 KB y ext4 tarda hasta ~30 s en pasar a la SD lo que ya esta en
memoria. Esta capa NO cambia el control, solo como se guardan los archivos:

  - los archivos que aterrizaje_pd_ff.py abre para escribir (aterrizaje_*.csv, resumen.csv) pasan
    su bufer al sistema cada FLUSH_S (en el hilo del control: es una copia a memoria, microsegundos);
  - un hilo aparte hace os.fsync() cada FSYNC_S (la escritura a la SD, que puede tardar decenas de
    ms, nunca bloquea el lazo de 50 Hz);
  - la consola (logs_real/consola_*.txt) ya se escribe linea por linea; tambien se le hace fsync.

Con un corte se pierde como mucho ~1 s de log.
"""
import builtins
import os
import threading
import time

FLUSH_S = 0.5
FSYNC_S = 1.0


class _Sincronizador(threading.Thread):
    """Hilo que hace fsync periodico de los archivos registrados."""

    def __init__(self, periodo):
        super().__init__(daemon=True, name="fsync_logs")
        self.periodo = periodo
        self.lock = threading.Lock()
        self.archivos = []

    def agregar(self, f):
        with self.lock:
            self.archivos.append(f)

    def quitar(self, f):
        with self.lock:
            if f in self.archivos:
                self.archivos.remove(f)

    def run(self):
        while True:
            time.sleep(self.periodo)
            with self.lock:
                vivos = [f for f in self.archivos if not f.closed]
                self.archivos = vivos
                for f in vivos:
                    try:
                        os.fsync(f.fileno())
                    except (OSError, ValueError):
                        pass


_sinc = None


def _sincronizador():
    global _sinc
    if _sinc is None:
        _sinc = _Sincronizador(FSYNC_S)
        _sinc.start()
    return _sinc


class ArchivoSeguro:
    """Envuelve un archivo de texto abierto para escribir: flush cada FLUSH_S y fsync en otro hilo.
    Se comporta como el archivo original (csv.writer, with, close)."""

    def __init__(self, f):
        self._f = f
        self._t_flush = time.monotonic()
        _sincronizador().agregar(f)

    def write(self, txt):
        n = self._f.write(txt)
        ahora = time.monotonic()
        if ahora - self._t_flush >= FLUSH_S:
            self._f.flush()
            self._t_flush = ahora
        return n

    def close(self):
        if self._f.closed:
            return
        try:
            self._f.flush()
            os.fsync(self._f.fileno())
        except (OSError, ValueError):
            pass
        # el lock evita cerrar el archivo mientras el hilo le hace fsync
        with _sincronizador().lock:
            self._f.close()
        _sincronizador().quitar(self._f)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    def __getattr__(self, nombre):
        return getattr(self._f, nombre)


def _open_seguro(ruta, mode="r", *args, **kw):
    f = builtins.open(ruta, mode, *args, **kw)
    if any(c in mode for c in "wax") and "b" not in mode:
        return ArchivoSeguro(f)
    return f


def instalar(modulo_control, modulo_real):
    """modulo_control: aterrizaje_pd_ff (sus open() de escritura pasan a ArchivoSeguro).
    modulo_real: aterrizaje_real (a la Consola se le agrega fsync periodico)."""
    modulo_control.open = _open_seguro      # global del modulo: tiene prioridad sobre builtins.open

    Consola = modulo_real.Consola
    init_orig, cerrar_orig = Consola.__init__, Consola.cerrar

    def init(self, ruta):
        init_orig(self, ruta)
        _sincronizador().agregar(self.f)

    def cerrar(self):
        try:
            self.f.flush()
            os.fsync(self.f.fileno())
        except (OSError, ValueError):
            pass
        with _sincronizador().lock:
            cerrar_orig(self)

    Consola.__init__, Consola.cerrar = init, cerrar
