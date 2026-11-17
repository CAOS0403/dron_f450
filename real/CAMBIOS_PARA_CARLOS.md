# Cambios para el dron real (desde el 16 nov 2026)

Todo lo de aquí está en `scripts/aterrizaje_pd_ff.py`, que `real/aterrizaje_real.py` usa tal cual.
**No cambió ningún valor de hardware de `config_dron.json`** (puertos, cámara, `arriba_imagen`, calibración,
geometría). Copiar la carpeta completa a la Pi (el código está en la rama `union-xy` del repositorio git local de Alberto).

Cada entrada dice qué cambia en vuelo y cómo probarlo. Están en el orden en que se hicieron.

## 1. Arranque: espera el primer ATTITUDE antes del chequeo de relojes (16 nov)
- **En vuelo:** nada. Antes, con `"fuente_z": "vz"` (el valor del config), el script podía terminar al
  arrancar con `No llega ATTITUDE del autopiloto. No vuelo asi.` aunque la telemetría sí llegaba
  (en SITL pasó 3 de 3 veces).
- **Probar:** en el banco, `python3 real/aterrizaje_real.py --freq 0` tres veces seguidas: debe llegar a
  `Telemetria: vz a .. Hz, ATTITUDE a .. Hz` y a `Relojes: camara/autopiloto = ~1` sin terminar.

## 2. Unión con la versión X-Y (8–10 nov): activación por el piloto y devolución del control
Es lo que ya conocían de la rama X-Y (LEEME_REAL.md, secciones 7 y 8), ahora junto con todo lo del F450.
- **En vuelo:** el piloto vuela en ALT_HOLD, centra el pad y pone GUIDED_NOGPS: empieza la secuencia.
  Si en 1.5 s no ve el pad, o lo pierde 0.5 s fuera del compromiso, el dron se queda nivelado (con el
  trim aprendido), sin subir ni bajar (por debajo de 0.5 m primero sube, máximo 3 s) y **el script pone
  ALT_HOLD**. Es el único cambio de modo que hace. Luego espera otro intento (switch fuera y dentro de
  GUIDED_NOGPS). Mientras espera, imprime dónde ve el pad y si está `CENTRADO, listo para activar`.
  También se agregan: estimador X-Y `rel` (usa la actitud del dron como entrada), compuertas X-Y para empezar
  el compromiso (e_xy ≤ 6 cm, deslizamiento ≤ 0.20 m/s), tolerancia de aborto que crece con la altura y un
  límite de inclinación para que el pad no salga de la imagen.
- **Requisito:** el radio necesita una posición del switch en GUIDED_NOGPS (20) y otra en ALT_HOLD (2)
  (LEEME_REAL.md, 8.1). **Palanca de aceleración al centro** al activar: al devolver el control en
  ALT_HOLD, una palanca baja hace descender al dron.
- **Si la altura del EKF no es creíble** (monitor del 12 nov) justo después de activar, ahora primero
  devuelve el control en ALT_HOLD y luego termina (antes terminaba dejando el dron en GUIDED_NOGPS sin
  comandos). El aviso sigue diciendo: STABILIZE y aterrizar.
- **Probar (LEEME_REAL.md, 8.4):** sin hélices, activar y tapar la cámara: debe salir
  `CONTROL DEVUELTO AL PILOTO (ALT_HOLD)` y el modo debe cambiar en el radio/GCS.

## 3. Predicción vertical acotada sin pad y contacto por tiempo (16 nov)
- **En vuelo:** sin ver el pad (lo normal en los últimos centímetros del compromiso), la altura estimada
  de la plataforma ya no se extrapola sin límite: aceleración a 0 y velocidad ≤ 0.3 m/s. Con el estimador
  `ca` (el que se usa si no se da `--freq`) la altura estimada llegaba a cientos de metros con el dron ya
  apoyado y el script nunca reconocía el contacto. Además, si el compromiso dura más de
  h_commit / v_commit + 3 s (≈ 4.1 s), se da por hecho el contacto.
- **Con `--al-tocar piloto` (el del dron real):** en el contacto el script deja el dron nivelado y
  empujando hacia abajo hasta que el piloto lo desarma, como antes.
- **Probar:** aterrizaje con la plataforma quieta: debe imprimir `CONTACTO` a lo más ~4 s después de
  `-> compromiso`.

## 4. Pad perdido según la última imagen con detección (16 nov)
- **En vuelo:** el tiempo "sin ver el pad" se mide desde la última imagen en que se detectó, no desde la
  última medición completa (esa espera la telemetría de su instante hasta 0.4 s; con las ráfagas de
  MAVProxy por UART el script creía perder el pad estando a la vista y devolvía el control).
  La telemetría vieja sigue abortando el descenso por su lado (`--t-tel-max` 0.5 s).
- **Probar:** en un hover sobre el pad quieto de 60 s con el script activo, no debe haber ningún
  `Pad perdido` ni `(sin deteccion hace ...)`.

## 5. Estimación X-Y robusta sin mediciones (16 nov)
- **En vuelo:** la aceleración X-Y estimada de la plataforma (que con `rel` incluye el sesgo del dron)
  se limita a 0.5 m/s², y sin detecciones por más de 0.15 s (también en el compromiso) vale el trim
  promediado de los últimos 2 s. Antes, un salto al cambiar de ID 1 a ID 2 podía dar un pico que, a
  ciegas, llevaba el dron 30–60 cm fuera del pad en los últimos centímetros.
- **Probar:** en los aterrizajes, `graficar_log.py` no debe mostrar `plat_aN`/`plat_aE` fuera de ±0.5 m/s².
