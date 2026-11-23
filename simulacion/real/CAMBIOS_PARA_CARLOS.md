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

## 6. Antes de devolver el control: 1 s subiendo nivelado para recuperar el pad (16 nov)
- **En vuelo:** al perder el pad (fuera del compromiso), el dron se nivela con el trim y sube a 0.3 m/s
  hasta 1.2 m (`--h-hover` + 0.4) durante 1 s más (`--t-recuperar`); si el pad reaparece, sigue solo.
  Si no, devuelve el control en ALT_HOLD como antes. En total: 1.5 s sin pad → ALT_HOLD (antes 0.5 s).
  Cerca de la plataforma (< 0.5 m) sigue la regla de antes: primero sube, máximo 3 s.
- **Probar:** en hover a ~0.8 m con el script activo, tapar la cámara 1 s y destaparla: debe seguir solo.
  Taparla 3 s: `CONTROL DEVUELTO AL PILOTO (ALT_HOLD)` ~1.5 s después de taparla, más alto que donde estaba.

## 7. El script mide la frecuencia de la plataforma (16–17 nov). Ya no hace falta `--freq`
- **En vuelo:** `--estimador auto` (nuevo valor por defecto): el estimador vertical empieza sin suponer
  frecuencia y, en cuanto mide el periodo de la oscilación con la cámara (unos 2 periodos: ~20 s a 0.1 Hz,
  ~7 s a 0.3 Hz), pasa al modelo armónico con ese periodo. La terminal imprime
  `periodo medido X s (f Hz): Z pasa al modelo armonico`. Con eso el dron sigue mejor la altura de la
  plataforma (RMS de altura offline 4–6 cm a 0.1–0.2 Hz).
- **`aterrizaje_real.py` ya no exige `--freq`.** Si se da `--estimador armonico --freq F`, funciona como
  antes (pero en las pruebas que cuentan no se le pasa la frecuencia).
- **Probar:** observar sin `--volar` con la plataforma oscilando a 0.2 Hz: el periodo medido debe salir
  4.5–5.5 s.

## 8. Sincronía por fase (17 nov, nuevo valor por defecto de `--sync`)
- **En vuelo:** después de alinear, el dron espera a **0.80 m** (`--h-espera`) en vez de a 0.40 m. Con el
  periodo y la fase medidos, calcula cuándo empezar a bajar para llegar a 0.40 m cuando la plataforma va
  ~45° antes de cruzar su media subiendo (`--fase-compromiso 315`), y baja sin detenerse. Antes esperaba a
  0.40 m hasta un periodo entero (10 s a 0.1 Hz) con el pad cerca del borde de la imagen: con la
  perturbación del F450 eso daba abortos y pad perdido. Si no logra sincronizar en 15 s, baja igual.
  Offline: |v_rel| al tocar 0.20–0.39 m/s (antes 0.32–0.47).
- **Lo que verá el piloto:** el dron se queda unos segundos a ~0.8 m sobre la plataforma y luego baja de
  un tirón hasta tocar (≈ 1.6 s de bajada + ≈ 1.5 s de compromiso).
- **Probar:** con la plataforma a 0.2 Hz, observar en la terminal `-> compromiso (... fase estimada ~300-330
  grados ...)` y que el contacto ocurra con la plataforma subiendo o en la cresta (`graficar_log.py`).

## 9. Aborto lateral temprano en el compromiso (17 nov)
- **En vuelo:** mientras el dron siga por encima de 0.20 m sobre la plataforma y vea el pad, el compromiso
  aborta (sube y reintenta) si el error lateral pasa de 7 cm (`--comp-abort-xy`). Más abajo no aborta,
  como antes. Con la perturbación medida el error crecía de 3–5 cm a 10–14 cm en los últimos 40 cm.
- **Probar:** en los logs, `ABORTO en el compromiso` solo debe aparecer con `h` > 20 cm.

## 10. Predicción y límites (resumen de 3 y 5) y chequeo de relojes (17 nov)
- El chequeo `Relojes: camara/autopiloto` ahora tolera el retraso de MAVProxy por UART (0.1 + 0.35 s /
  ventana ≈ 0.24). Con 0.1 fijo, una ráfaga retenida al final de la ventana hacía que el script se negara a
  volar (`El reloj de la camara avanza 1.12 veces...`). Una desincronización real sigue deteniéndolo.

## 11. Filtro X-Y menos nervioso: ruido de medición del doble (17 nov)
- **En vuelo:** el filtro horizontal supone que la medición del pad tiene el doble de ruido que antes
  (`--r-xy-escala 2`, solo con la salida actitud). Con la cámara del F450 moviéndose, el filtro anterior
  "perseguía" el ruido: la aceleración estimada de la plataforma (que entra directo al comando) variaba
  ±0.3 m/s² con el dron quieto y el dron derivaba 10–20 cm. En la simulación ajustada a Gazebo la tasa de
  éxito pasó de 11/36 a 31/36.
- **Probar:** hover de 30 s sobre el pad quieto: en `graficar_log.py` el error horizontal debe quedar en
  pocos cm y `plat_aN`/`plat_aE` en ±0.1–0.2 m/s².

## 12. Sincronía por fase con ventana (17 nov)
- **En vuelo:** a 0.80 m el dron empieza a bajar en cuanto está asentado y centrado a ≤ 8 cm, si la fase
  en que llegará a 0.40 m queda a ±60° de la planeada (antes: un solo instante por periodo, uno cada 10 s
  a 0.1 Hz). `--fase-ventana 0` = como antes.
- **Probar:** con la plataforma a 0.1 Hz, el tiempo desde `-> descenso` hasta `-> compromiso` no debe pasar
  de un periodo si el dron está centrado.

## 13. Lanzador del dron real: opciones de simulación bloqueadas y consola en archivo (19 nov)
- **En vuelo:** nada en el control. `aterrizaje_real.py` ahora rechaza cualquier opción de solo simulación
  (`--ruido-f450`, `--retraso-f450`, `--perdida-f450`, `--perdida-det`, `--rafaga-det`, `--perturbacion-f450`,
  `--modelo`, `--world`, `--topic`, `--z-plat`, `--plat-xy`) aunque se escriba abreviada (`--pert`) o con `=`:
  revisa el valor final de cada una contra su valor por defecto. Antes se revisaban cinco y no todas las
  variantes. Al arrancar comprueba además que la cámara no da verdad de terreno y que el enlace no lleva
  perturbaciones inyectadas.
- **Nuevo:** todo lo que imprime el script se copia a `logs_real/consola_<fecha>.txt` (latencia de la
  cámara, edad de las imágenes, tasa de detección y resumen de cada intento), para el análisis después del vuelo.
- **Probar:** `python3 real/aterrizaje_real.py --perturbacion-f450` debe terminar con
  `opciones solo para la simulacion`; sin opciones debe arrancar en OBSERVAR y dejar el archivo de consola.
  En la PC: `tools/probar_lanzador_real.py` (sin hardware).
- **Instalación:** ahora con `instalar_pi.sh` del paquete (venv con versiones fijas) y
  `real/verificar_instalacion.py`; ver el README del paquete (`paquete_pi/README.md`).

## Mediciones que pedimos (17 nov)
En la simulación, con la perturbación horizontal medida el 12 nov (0.10 m/s²), el dron deriva ±10 cm y
solo ~1/3 de los aterrizajes se completa; sin ella aterriza 6/6 con < 4 cm. Las ganancias no se pueden subir
porque, con la respuesta de actitud medida (τ 0.20 s, inclinación ×1.2), el margen de fase bajaría de 30°.
Pero el 12 nov el dron voló estable con Kp 2.0 / Kd 1.5 (15° con esa planta): los datos parecen pesimistas.
1. **Escalones de actitud en hover** (GUIDED_NOGPS, ±2° y ±4°, 1.5 s, roll y pitch, con el piloto listo):
   `tools/escalones_actitud.py` hace lo mismo en Gazebo; con el log de MAVLink (ATTITUDE y comando) se
   analiza igual (`--solo-analizar`). Interesa: retardo, τ y si la inclinación es de verdad 1.2 × la pedida.
2. **Hover de 60 s sobre el pad quieto** con `python3 real/aterrizaje_real.py` observando (sin `--volar`)
   mientras tu script sostiene el hover: da la perturbación horizontal con la medición de la cámara.

## Ganancias horizontales: sin cambio
ωn 1.0 / ζ 0.9 / Ki 0.3. Con la planta medida (retardo 0.13 s + visión → 0.17 s, τ 0.20 s, ganancia de
inclinación 1.2) el margen de fase es **32.5°**; con ωn 1.1 bajaría a 29° (< 30°), así que no se subieron.
Con un retardo de 0.21 s o τ 0.27 s el margen baja a 27–28°: si en vuelo se ve oscilación horizontal de
~0.4 Hz, bajar a `--wn-xy 0.9` (35.8°).
