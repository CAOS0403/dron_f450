# Aterrizaje autónomo del F450 sobre la plataforma: paquete para la Raspberry Pi 5

Para Carlos y su Claude. Este paquete lleva al F450 el programa de aterrizaje que se desarrolló en la simulación
(Gazebo + ArduPilot SITL). Conocen el dron; este documento explica el código: qué hace, cómo se instala, cómo se
lanza, qué necesita del Pixhawk y cómo comparar después el vuelo con lo que predijo la simulación.
La integración en el dron, las pruebas y la seguridad del vuelo quedan a su cargo.

La versión exacta (commit del repositorio y sha256 de cada archivo) está en `pi/VERSION.txt`.

| Carpeta | Dónde se usa | Contenido |
|---|---|---|
| `pi/` | **Raspberry Pi** (copiar como `~/dron_real`) | control y visión (`scripts/`), lanzador y cámara (`real/`), `config_dron.json`, calibración, instalador |
| `pc/` | PC (Linux, WSL o macOS) | copia de logs, herramientas de análisis, referencia de la simulación |

Nada de Gazebo, SITL ni la prueba offline entra en `pi/`.

---

## 1. Qué es el programa y en qué difiere del de Carlos

`real/aterrizaje_real.py` es un lanzador delgado: lee `config_dron.json`, abre la cámara OV9281 con picamera2 y
el enlace MAVLink, y ejecuta **la misma clase `Aterrizaje` de `scripts/aterrizaje_pd_ff.py` que se probó en
Gazebo**, con la salida `actitud`: `SET_ATTITUDE_TARGET` en GUIDED_NOGPS (cabeceo y alabeo del PD+FF horizontal,
empuje = tasa de ascenso). Es la arquitectura de Carlos (`hover_1m.py` / `aterrizar.py`) más lo que se desarrolló
en la simulación.

| | Control de Carlos (`hover_1m.py`, `aterrizar.py`) | Este programa |
|---|---|---|
| Modo y mensaje | GUIDED_NOGPS, `SET_ATTITUDE_TARGET` | Igual |
| Activación | — | El piloto vuela en ALT_HOLD, centra el pad y pone **GUIDED_NOGPS con el switch**: eso arranca la secuencia. El script **nunca arma** |
| Medición horizontal | Pose del marcador, compensada con la actitud actual | Pose del pad **con la actitud del instante de la foto** (historial de ATTITUDE, relojes sincronizados) |
| Estimador X-Y | — (PD sobre la medición) | Kalman `rel`: posición y velocidad relativas pad − dron y aceleración de la plataforma; la aceleración del dron (de su actitud) entra como dato conocido. La aceleración estimada absorbe sesgo de nivel, viento y el movimiento X-Y de la plataforma |
| Estimador Z | — | `auto`: aceleración constante hasta **medir el periodo de la plataforma con la cámara** (~2 periodos); luego modelo armónico con ese periodo. **No se le da la frecuencia** |
| Altura del dron | — | Integral de la `vz` del EKF (`GLOBAL_POSITION_INT.vz`); el barómetro es demasiado ruidoso. El control vertical es relativo al pad, así que la deriva lenta se cancela |
| Ley de control X-Y | PD, Kp 2.0 / Kd 1.5, ±7°, sin integral | PD + feedforward, **ωn 1.0, ζ 0.9 (Kp 1.0, Kd 1.8) + integral Ki 0.3**, ±8°. Margen de fase 32.5° con la planta medida del F450 (Carlos: 15°) |
| Fases | Baja si el error < 10 cm | **alinear** (0.80 m, ≤ 8 cm durante 0.5 s) → **descenso** a la altura de espera (0.80 m) → **sincronía por fase** → bajada planeada hasta 0.40 m → **compromiso** (0.35 m/s hasta tocar) → contacto. En el descenso solo baja si e_xy < min(12 cm, max(4 cm, 0.25·h)) |
| Sincronía | No | Con el periodo y la fase medidos, calcula cuándo empezar a bajar para llegar a 0.40 m cuando la plataforma va ~45° antes de cruzar su media subiendo (`--fase-compromiso 315`, ventana ±60°). Si en 15 s no sincroniza, baja igual |
| Abortos | — | Error lateral que crece con la altura (12–20 cm); en el compromiso, > 7 cm mientras h > 0.20 m; altura; telemetría vieja (> 0.5 s). Abortar = subir y volver a alinear |
| Pad perdido | 0.3 s: nivelado, altura constante, reinicio | 0.3 s: nivelado **con el trim aprendido**; 0.5 s: sube 1 s más (hasta 1.2 m) para recuperarlo; si no, **devuelve el control: pone ALT_HOLD** (único cambio de modo que hace). Por debajo de 0.5 m primero sube (máx. 3 s). Sin pad 1.5 s tras activar: devuelve. En el compromiso no aborta por pad perdido (los últimos cm son a ciegas por diseño) |
| Contacto | — | **No desarma** (`--al-tocar piloto`): deja el dron nivelado y bajando hasta que el piloto desarma |
| Seguridad adicional | — | Límite de acercamiento a la plataforma (v ≤ (h − 5 cm)/0.7 s), límite de inclinación para que el pad no salga de la imagen, monitor de altura del EKF (vibración, 10 nov), telemetría ≥ 20 Hz para volar, chequeo de relojes cámara/Pixhawk, revisión de `GUID_OPTIONS` |

Sin `--volar` el programa **solo observa**: visión, estimadores y log, sin mandar nada al Pixhawk.

## 2. Estructura de archivos y qué hace cada módulo

```
pi/
  instalar_pi.sh, requisitos_trixie.txt, requisitos_bookworm.txt, VERSION.txt
  scripts/aterrizaje_pd_ff.py   control completo (el mismo archivo que en la simulación)
  scripts/vision_pad.py         detección del pad (DetectorPad) y geometría del pad anidado
  real/aterrizaje_real.py       lanzador del dron real (punto de entrada)
  real/entradas_pi.py           cámara (picamera2), reloj, lectura de config y calibración
  real/prueba_camara.py         prueba en banco: cámara, detección, latencia, orientación, enlace
  real/verificar_instalacion.py comprueba versiones, detector y cámara (lo corre instalar_pi.sh)
  real/config_dron.json         cámara, calibración, geometría, pad, MAVLink (datos de Carlos)
  real/calib.json, calib.npz    calibración de la OV9281 (3 nov, 1280×800, RMS 0.121 px); el config usa calib.npz, que es idéntico
pc/
  copiar_logs.sh, analizar_vuelo.sh, referencia_simulacion.json, requisitos_pc.txt
  tools/graficar_log.py, comparar_resumen.py, analizar_vuelo_f450.py, comparar_vuelo_sim.py
```

Dentro de `scripts/aterrizaje_pd_ff.py` (≈ 3000 líneas), las clases que corren en el dron:

| Clase / función | Qué hace |
|---|---|
| `Vehiculo` | Enlace MAVLink: pide y vigila las tasas, historial de altura y actitud, sincroniza el reloj del Pixhawk con el de la Pi (`SincroTiempo`), manda `SET_ATTITUDE_TARGET`, cambia a ALT_HOLD al devolver el control |
| `Aterrizaje` | Hilo de visión (`_vision`, `_emparejar`, `_medicion`), espera de activación (`_intento`), máquina de estados y ley de control (`_lazo`), log y resumen |
| `PlatformKF`, `AxisKF` | Filtros de Kalman de la plataforma (Z: `ca`/armónico; X-Y: `rel`) con compensación de latencia |
| `EstimadorFase` | Periodo y fase de la oscilación medidos en línea (sincronía y modelo armónico) |
| `SincroContacto` | Sincronía del compromiso (modos `subida`/`cresta`; el de por defecto es `fase`, dentro de `_lazo`) |
| `MonitorAltura` | Detecta altura del EKF no creíble (vibración): no toma el control y avisa STABILIZE |
| `argumentos()` | Todas las opciones y sus valores por defecto |

Clases que existen en el archivo pero **solo usa la simulación** y que el lanzador real nunca crea:
`EntradasGazebo`, `RuidoAltura`, `RetrasoMAVLink`, `PerdidaDeteccion`, `PerturbacionActitud`, `CamaraReal`
(en `vision_pad.py`). El lanzador rechaza las opciones que las activan (sección 4.4).

### 2.1 Detección del pad y su interfaz (para integrar el pad con anillo)

La detección está **solo** en `scripts/vision_pad.py`, clase `DetectorPad`. El control la crea una vez en
`Aterrizaje.__init__` (`aterrizaje_pd_ff.py`, línea ~1219) y la llama en el hilo de visión con cada cuadro
(`Aterrizaje._vision`, línea ~1330):

```python
self.pad = DetectorPad(a.lado_grande, a.lado_chico, K_=K, dist=dist,
                       centro_chico=a.centro_chico, preferir=a.preferir)
...
dets = self.pad.detectar(gris)      # gris: imagen uint8 H×W (1280×800), plano Y de la OV9281
d = dets[0]                         # solo se usa la primera (la preferida)
```

**Contrato de `detectar(gris)`:** devuelve una lista (vacía si no hay pad) de diccionarios, ordenada por preferencia:

| Clave | Tipo | La usa el control para |
|---|---|---|
| `punto_cv` | ndarray (3,) [m] | **Lo esencial.** Punto de aterrizaje (centro del pad) en el marco de la cámara de OpenCV: x a la derecha de la imagen, y hacia abajo, z hacia adelante del lente (= distancia al pad). El control lo pasa al marco del dron con `R_cam`/`t_cam` del config y a NED con la actitud del instante de la foto |
| `lado_px` | float [px] | Tamaño aparente. Si es < 25 px (`--px-ref`) la medición pesa menos en el filtro, ∝ (25/lado_px) |
| `id` | int | Estadísticas y log (`id1`, `id2` en el resumen; cualquier entero sirve) |
| `esquinas` | ndarray (N, 2) [px] | Su promedio da la posición del pad en la imagen (aviso “CENTRADO” para el piloto y límite de inclinación por campo de visión) |
| `rvec`, `tvec` | de `solvePnP` | Solo informativos |

Lo que hace hoy: ArUco `DICT_4X4_50`, ID 1 de 18 cm con el ID 2 de 2 cm dentro de su celda (2, 2) (pad anidado).
Detalles que importan:
- Con 1280×800, cuando la cámara resuelve el ID 2 el detector de OpenCV deja de leer el ID 1 (por debajo de
  ~1.6 m). Si no aparece, el ID 1 se busca otra vez en la imagen reducida a 1/2, 1/4 y 1/8 y sus esquinas se
  refinan en la imagen completa (`_buscar_id1_reducido`).
- `preferir="grande"`: se usa el ID 1 mientras se vea (hasta ~0.3–0.5 m de lente a pad) y luego el ID 2.
- Se descartan marcadores de menos de 20 px (`PX_MIN`) y se corrige 1 bit (`errorCorrectionRate` 1.0).
- La pose es `solvePnP(..., SOLVEPNP_IPPE_SQUARE)` con la calibración real (K y distorsión).

**Para el pad con anillo:** basta con otra clase con el mismo método `detectar(gris)` que devuelva ese contrato
(como mínimo `punto_cv`, `lado_px`, `id` y `esquinas`) y crearla en lugar de `DetectorPad` en esa línea de
`Aterrizaje.__init__`. El resto del control no cambia. Recomendaciones: dar en `lado_px` un tamaño equivalente
(p. ej. el diámetro del anillo en px) para que el peso de la medición siga teniendo sentido; mantener el punto
de aterrizaje en el mismo lugar físico; medir el tiempo por cuadro en la Pi (`prueba_camara.py`): con más de
~33 ms la pose baja de 30 Hz y el criterio es ≥ 20 Hz. `real/verificar_instalacion.py` tiene una autoprueba
que puede servir de plantilla.

## 3. Instalación en la Raspberry Pi 5

### 3.1 Copiar

```bash
# desde la PC (o con una memoria USB)
scp -r pi/ <usuario>@<ip-de-la-pi>:dron_real
```

### 3.2 Instalar

```bash
cd ~/dron_real
./instalar_pi.sh
```

El script (se puede repetir):
1. instala con apt `python3-venv`, `python3-pip` y `python3-picamera2` (picamera2 y libcamera **no** se instalan
   con pip: dependen del libcamera del sistema);
2. crea `~/dron_real/.venv` con `--system-site-packages` (para ver picamera2);
3. instala con pip, solo ruedas precompiladas y con **versión y hash fijos**, `numpy`, `opencv-python-headless`
   (incluye `aruco`), `pymavlink` (+ `lxml`, `fastcrc`), según la versión del sistema;
4. corre `real/verificar_instalacion.py` y guarda la lista de lo instalado en `versiones_instaladas.txt`.

No toca MAVProxy, el servicio del grabador, `config.txt`, ni parámetros del Pixhawk.

| Sistema | Python | numpy | OpenCV | pymavlink | ¿Igual que la simulación? |
|---|---|---|---|---|---|
| Simulación (PC) | 3.10.12 | 2.2.6 | 5.0.0 (opencv-python 5.0.0.93) | 2.4.50 | — |
| Raspberry Pi OS 13 **Trixie** | 3.13 (del sistema) | 2.2.6 | 5.0.0 (headless 5.0.0.93) | 2.4.50 | **Sí** (salvo Python) |
| Raspberry Pi OS 12 **Bookworm** | 3.11 (del sistema) | 1.24.2 (de apt) | **4.10.0** (headless 4.10.0.84) | 2.4.50 | No: ver 3.3 |

Saber cuál tienen: `grep VERSION_CODENAME /etc/os-release`. Se necesita el sistema de **64 bits**.

### 3.3 Advertencias de versiones (cambios de comportamiento respecto a la simulación)

1. **Bookworm: numpy 1.x obliga a OpenCV 4.10.** El `python3-picamera2` de apt de Bookworm (y sus extensiones
   compiladas, p. ej. simplejpeg) está compilado contra numpy 1.24; con numpy 2 en el venv picamera2 falla al
   importar. OpenCV 5 exige numpy ≥ 2. Por eso en Bookworm se instala OpenCV 4.10.0.84 con el numpy 1.24.2 de apt.
   **Medido** (`resultados_offline/aruco_versiones_19nov.txt` del repositorio: 168 imágenes sintéticas de la cámara del F450
   con la calibración real, lente a 0.07–2.0 m, desplazado e inclinado): 4.10 detecta lo mismo que 5.0
   (135 contra 134 imágenes); en 5 de 168 imágenes, entre 0.3 y 0.6 m, elige otro ID; con el mismo ID el punto
   difiere ≤ 1.2 mm. Tiempo por cuadro en la PC: 8.2 ms contra 7.6 ms. **Diferencia esperable en vuelo: el
   cambio de ID 1 a ID 2 puede ocurrir unos centímetros más arriba o más abajo.**
2. **No usar el OpenCV de apt de Bookworm (4.6.0).** Antes de 4.7 la API de ArUco es otra
   (`DetectorParameters_create` + `detectMarkers` en vez de `ArucoDetector`). `vision_pad.py` soporta las dos,
   pero el detector anterior se comporta distinto con el pad anidado: lee el ID 1 directamente hasta ~0.3 m (nunca
   necesita la imagen reducida) y pasa al ID 2 más abajo; 13 de 168 imágenes con otro ID y hasta 2.7 mm de
   diferencia. El venv evita que se use: el OpenCV del venv tiene prioridad. `verificar_instalacion.py` avisa si
   el OpenCV importado es < 4.7.
3. **API de dibujo de marcadores:** `cv2.aruco.drawMarker` (< 4.7) pasó a `generateImageMarker`. Solo afecta a
   herramientas que dibujan el pad (la autoprueba ya maneja las dos), no al control.
4. **Python 3.11/3.13 contra 3.10:** el código no usa nada que cambie entre esas versiones.
5. **`opencv-python-headless`** en vez de `opencv-python`: mismo OpenCV sin interfaz gráfica (la Pi vuela sin
   pantalla y así no hay conflicto con Qt). Nada del programa de vuelo abre ventanas.

Las ruedas de aarch64 de todas las versiones fijadas se comprobaron en PyPI (19 nov 2026) y los archivos de
requisitos se resolvieron con `--require-hashes` para Python 3.11 y 3.13 en aarch64. **La instalación no se ha
corrido en una Pi**: lo que diga `verificar_instalacion.py` allí manda.

### 3.4 Verificación

```bash
source ~/dron_real/.venv/bin/activate
python3 real/verificar_instalacion.py        # versiones, autoprueba del detector, cámara
python3 real/prueba_camara.py --segundos 30  # cámara real: detección ≥ 25 Hz, latencia, orientación
python3 real/prueba_camara.py --mav udpin:127.0.0.1:14552 --segundos 30   # + Pixhawk (puerto de lecturas)
```

## 4. Cómo lanzar el programa

### 4.1 Enlace (MAVProxy en la Pi, como lo dejó Carlos)

| Puerto UDP | Uso |
|---|---|
| **14551** | Scripts de control: **este programa** (`udpin:127.0.0.1:14551`, en `config_dron.json`). Nunca dos scripts de control a la vez (no correrlo junto con `hover_1m.py`) |
| 14552 | Lecturas (`prueba_camara.py --mav`) |
| 14553 | Grabador de vuelo (puede seguir corriendo) |
| 14550 | Estaciones de tierra |

Pixhawk ↔ Pi por TELEM2 a 921600 baudios. MAVProxy entrega por ráfagas (p95 ~170 ms, máx. ~300 ms); el programa
lo tolera (espera la telemetría de cada foto hasta 0.4 s; aborta el descenso si pasa de 0.5 s). Si se cambia a
mavlink-router basta con apuntar `mavlink.url` del config al puerto nuevo.

### 4.2 Lanzar

```bash
source ~/dron_real/.venv/bin/activate
cd ~/dron_real
python3 real/aterrizaje_real.py                              # OBSERVAR: no manda nada (banco, hover manual)
python3 real/aterrizaje_real.py --volar --etiqueta "quieta"  # VOLAR: manda comandos en GUIDED_NOGPS
```

No hace falta `--freq`: el programa mide la frecuencia de la plataforma. Se termina con Ctrl+C (deja el dron
nivelado y manteniendo altura en GUIDED_NOGPS: el piloto toma el control). Después de devolver el control
espera el siguiente intento (switch fuera de GUIDED_NOGPS y otra vez dentro).

### 4.3 Secuencia en vuelo (modos)

1. El piloto despega y vuela en **ALT_HOLD**, lleva el dron a ~0.8–1.5 m con el pad **debajo y centrado**. La
   terminal imprime dónde ve el pad y `CENTRADO, listo para activar`.
2. **Palanca de aceleración al centro** y switch a **GUIDED_NOGPS**: empieza la secuencia autónoma.
3. Para cancelar en cualquier momento: switch a ALT_HOLD (o STABILIZE). El programa termina el intento en el acto.
4. Si pierde el pad, el programa pone **ALT_HOLD** (`CONTROL DEVUELTO AL PILOTO`): sin GPS el dron deriva en
   horizontal; el piloto corrige de inmediato.
5. Si imprime `ALTURA DEL EKF NO CREIBLE`: **STABILIZE** y aterrizar (ALT_HOLD usa la misma altura del EKF).
6. Al contacto el dron queda nivelado y bajando: **el piloto desarma**.

### 4.4 Opciones principales y valores por defecto (con la salida actitud del dron real)

Lo que fija el lanzador o `config_dron.json`: `--salida actitud`, `--sync`, `--mav udpin:127.0.0.1:14551`,
`--fuente-z vz`, `--tasa-min 20`, `--lado-grande 0.18`, `--lado-chico 0.02`, `--preferir grande`,
`--logdir logs_real`. Todo lo demás se puede cambiar en la línea de comandos (`python3 real/aterrizaje_real.py --help`).

| Opción | Defecto | Qué es |
|---|---|---|
| `--volar` | (no) | Sin ella solo observa |
| `--etiqueta` | "" | Texto para `logs_real/resumen.csv` |
| `--estimador` | `auto` | Z de la plataforma: `ca` → armónico con el periodo medido. `armonico --freq F` = frecuencia conocida |
| `--wn-xy`, `--zeta-xy`, `--ki-xy` | 1.0, 0.9, 0.3 | PD + integral horizontal (Kp 1.0, Kd 1.8). Si hay vaivén de ~0.4 Hz: `--wn-xy 0.9` (35.8° de margen) |
| `--ang-max` | 8° | Cabeceo/alabeo máximo |
| `--h-hover`, `--h-espera`, `--h-commit` | 0.80, 0.80, 0.40 m | Alineación, espera de la sincronía, inicio del compromiso (alturas de las patas sobre la plataforma) |
| `--align-tol`, `--align-time` | 0.08 m, 0.5 s | Para empezar a bajar |
| `--v-descend`, `--v-commit` | 0.25, 0.35 m/s | Bajada y compromiso |
| `--fase-compromiso`, `--fase-ventana` | 315°, ±60° | Sincronía por fase |
| `--sync-max` | 15 s | Espera máxima de sincronía |
| `--comp-abort-xy`, `--comp-abort-h` | 0.07 m, 0.20 m | Aborto lateral en el compromiso |
| `--t-buscar`, `--t-devolver`, `--t-recuperar` | 1.5, 0.5, 1.0 s | Pad no visto al activar / perdido / subida para recuperarlo |
| `--h-devolver-min` | 0.5 m | Por debajo, sube antes de devolver el control |
| `--modo-piloto` | ALT_HOLD | Modo al devolver el control |
| `--al-tocar` | `piloto` | No desarma |
| `--t-tel-max`, `--espera-tel` | 0.5, 0.4 s | Telemetría vieja que aborta / espera de la telemetría de cada foto |
| `--t-max` | 90 s | Tiempo máximo por intento |
| `--un-intento` | (no) | Termina tras el primer intento |
| `--sin-monitor`, `--sin-limite` | — | **No se permiten con `--volar`** |

**Opciones de solo simulación** (`--ruido-f450`, `--retraso-f450`, `--perdida-f450`, `--perdida-det`,
`--rafaga-det`, `--perturbacion-f450`, `--modelo`, `--world`, `--topic`, `--z-plat`, `--plat-xy`): el lanzador
las rechaza, también abreviadas (`--pert`) o con `=`, porque revisa el valor final de cada una. En el dron no hay
verdad de terreno (`EntradasPi.verdad()` devuelve `None` y se comprueba al arrancar).

### 4.5 Qué deja en `logs_real/`

| Archivo | Contenido |
|---|---|
| `aterrizaje_<fecha>.csv` | Un archivo por intento, 50 Hz: fase, ID, estimaciones, comandos (`roll_c`, `pitch_c`, `thrust`), actitud, edad de la telemetría, monitor. Columnas `gt_*` vacías (no hay verdad de terreno) |
| `consola_<fecha>.txt` | Copia de todo lo que imprime (latencia de la cámara, edad de las imágenes, resumen de cada intento) |
| `resumen.csv` | Una fila por intento: resultado, tiempo, abortos, tasa de detección, e_xy y v_rel **estimados** al tocar |

## 5. Requisitos en el Pixhawk

Solo lo que el programa necesita y por qué; Carlos lo compara con su configuración actual.

| Requisito | Valor que necesita | Por qué |
|---|---|---|
| Firmware | ArduCopter 4.7.1 (el de la simulación) | Escala del empuje en `SET_ATTITUDE_TARGET` y modos verificados con esa versión |
| Modo **GUIDED_NOGPS** (20) en una posición del switch (`FLTMODE_CH`, `FLTMODEn`) | Obligatorio | Es la orden de inicio: el programa solo manda comandos mientras el Pixhawk está armado y en GUIDED_NOGPS |
| **ALT_HOLD** (2) en otra posición | Obligatorio | Vuelo manual antes de activar y modo al que el programa devuelve el control (`--modo-piloto`); con la palanca al centro mantiene la altura |
| **STABILIZE** (0) en otra posición | Recomendado | Salida si la altura del EKF no es creíble (vibración): ALT_HOLD no sirve en ese caso |
| `GUID_OPTIONS` | **bit 3 (valor 8) en 0** | Con el bit 3 el `thrust` es empuje directo, no tasa de ascenso: 0.5 dejaría de “mantener altura”. El programa lo lee y no arranca si está activo |
| `WP_SPD_UP`, `WP_SPD_DN` | Los que tenga (simulación: 2.5 y 1.5 m/s) | El empuje se escala con ellos: tasa = (thrust − 0.5)·2·WP_SPD_UP al subir, (0.5 − thrust)·2·WP_SPD_DN al bajar. El programa los lee al arrancar; si no los encuentra usa 2.5/1.5 |
| `GUID_TIMEOUT` | > 0 (simulación: 3 s) | Si el programa deja de mandar, ArduCopter se nivela y mantiene altura al vencer el plazo (sin GPS deriva) |
| `ATC_INPUT_TC` | El de la medición (0.1 s en la simulación) | La respuesta de actitud medida (retardo 0.13 s, τ 0.20 s, ×1.2) y el margen de fase de las ganancias dependen de él. Si se cambia, repetir la medición |
| `ATC_ANGLE_MAX` (en 4.7.1; antes `ANGLE_MAX`) | ≥ 8° (simulación: 30°) | El programa pide hasta ±8° (`--ang-max`) |
| Telemetría por TELEM2 (`SERIAL2_PROTOCOL` 2, 921600) | `ATTITUDE` y `GLOBAL_POSITION_INT` a **≥ 20 Hz** reales | El programa pide con `SET_MESSAGE_INTERVAL` ATTITUDE (30), LOCAL_POSITION_NED (32), GLOBAL_POSITION_INT (33) y VFR_HUD (74) a 50 Hz, SCALED_PRESSURE (29) a 20 Hz, VIBRATION (241) a 10 Hz y EKF_STATUS_REPORT (193) a 5 Hz, **y lo repite cada 2 s** (un `REQUEST_DATA_STREAM` de una estación de tierra o de MAVProxy los regresa a la tasa del stream, `SR2_*`/`MAVx_*`). Con menos de 20 Hz no vuela. MAVProxy debe reenviar `SET_MESSAGE_INTERVAL` al Pixhawk |
| EKF sin GPS | `vz` del EKF utilizable | La altura del dron es la integral de `GLOBAL_POSITION_INT.vz`. El monitor revisa SCALED_PRESSURE, VIBRATION y EKF_STATUS_REPORT (si no llegan, avisa y no hace esas pruebas) |
| `FS_GCS_ENABLE` | Decisión del equipo | Con 0 no hay failsafe si se cae el enlace con la Pi; el programa lo avisa |
| Armado | — | El programa **nunca arma**; tampoco desarma con la salida actitud |

## 6. Análisis después del vuelo (en la PC)

### 6.1 Copiar los logs

```bash
cd pc
./copiar_logs.sh <usuario>@<ip-de-la-pi>                        # solo logs_real/
./copiar_logs.sh <usuario>@<ip-de-la-pi> <carpeta del grabador>  # + sesiones sesion_NNN del grabador
```

Deja todo en `pc/logs_vuelo/<fecha>/logs_real/` (y `grabador/`). Usa rsync: se puede repetir y solo trae lo nuevo.
Desde Windows sin WSL: `scp -r <usuario>@<ip>:dron_real/logs_real .\logs_vuelo\<fecha>\`.

### 6.2 Analizar

```bash
pip install -r requisitos_pc.txt                    # una vez (numpy, scipy, pandas, matplotlib)
./analizar_vuelo.sh logs_vuelo/<fecha> --condicion zz --freq-plataforma 0.2
```

`--condicion` elige la referencia de la simulación: `z` (plataforma solo en Z), `zz` (Z + zigzag), `sin`
(diagnóstico sin perturbación horizontal). `--freq-plataforma` es la frecuencia programada en la plataforma,
solo para comparar con el periodo que midió el programa. Resultado en `logs_vuelo/<fecha>/analisis/`:

| Herramienta | Con qué logs | Qué da |
|---|---|---|
| `tools/graficar_log.py <aterrizaje_*.csv>` | Cada intento | Gráfica (`.png`) y diagnóstico: oscilación en altura y X-Y, ritmo del lazo, huecos, edad de la telemetría, saturación |
| `tools/comparar_resumen.py resumen.csv --exy 0.10` | `resumen.csv` | Tabla por etiqueta: resultados, e_xy y v_rel estimados, tiempos |
| `tools/comparar_vuelo_sim.py vuelo <carpeta>` | CSV + consola + resumen | **Informe vuelo contra simulación** (`informe_vs_simulacion.md`, sección 6.3) |
| `tools/analizar_vuelo_f450.py <sesion_NNN> --hover <hover_*.csv>` | Sesiones del grabador | Vibración, monitor de altura, respuesta objetivo → actitud del Pixhawk. `analizar_vuelo.sh` le pasa los logs del programa convertidos al formato de los `hover_*.csv` de Carlos (`--exportar-hover`), y la herramienta los alinea con el grabador por el roll: así sale también comando → objetivo → actitud y la detección con el pad en la imagen |

Cada herramienta se puede correr sola; `analizar_vuelo.sh` solo las encadena.

### 6.3 Qué compara el informe y qué predijo la simulación

`comparar_vuelo_sim.py` aplica **la misma receta** a los logs del vuelo y a los de la campaña B4 de Gazebo
(modelo F450 con la cámara y la calibración reales, SITL con los parámetros del F450, todas las perturbaciones
medidas activas); la referencia ya calculada está en `pc/referencia_simulacion.json`. Así la comparación es con lo
que la simulación produjo con el mismo cálculo, no solo con los parámetros del modelo.

Valores de la referencia (mediana y p10–p90 por intento; B4, 0.1/0.2/0.3 Hz juntas):

| Métrica | Z sola, con perturbación (`z`) | Z + zigzag, con perturbación (`zz`) | Sin perturbación (`sin`) | Modelo inyectado / criterio |
|---|---|---|---|---|
| Respuesta de actitud: retardo T [s] | 0.14 (0.12–0.15) | 0.14 (0.12–0.15) | 0.14 (0.12–0.15) | 0.13 |
| Respuesta de actitud: τ [s] | 0.26 (0.18–0.35) | 0.24 (0.18–0.33) | 0.19 (0.17–0.29) | 0.2 |
| Respuesta de actitud: ganancia K | 1.49 (1.15–1.91) | 1.40 (1.17–1.85) | 1.22 (1.12–1.52) | 1.2 |
| Perturbación: sesgo por eje [m/s²] | 0.072 (0.047–0.093) | 0.072 (0.049–0.093) | 0.012 (0.005–0.032) | 0.064 |
| Perturbación: desviación por eje [m/s²] | 0.233 (0.175–0.277) | 0.246 (0.200–0.294) | 0.191 (0.077–0.311) | 0.1 (más ruido del estimador) |
| Perturbación: correlación [s] | 0.16 (0.14–0.16) | 0.16 (0.14–0.16) | 0.16 (0.14–0.20) | 1.0 |
| Detecciones / imágenes [%] | 91.1 (75.4–93.4) | 90.9 (73.9–92.9) | 89.0 (80.6–93.1) | 95 (pérdida en ráfagas) |
| Detecciones por segundo [Hz] | 54.4 (47.2–56.4) | 54.8 (48.7–56.2) | 55.0 (52.3–56.8) | ≥ 20 (criterio) |
| Edad de la imagen, p95 [ms] | 26 (22–30) | 21 (19–27) | 26 (24–29) | — (Gazebo) |
| Edad de la telemetría, p95 [ms] | 170 (146–188) | 171 (138–188) | 173 (147–194) | 170 |
| Edad de la telemetría, máx [ms] | 302 (271–310) | 302 (283–311) | 300 (284–308) | 300 |
| e_xy al tocar, estimado [cm] | 6.7 (2.4–9.3) | 6.7 (2.1–12.2) | 2.2 (0.7–5.4) | ≤ 10 (criterio) |
| e_xy al tocar, verdad de Gazebo [cm] | 6.3 (2.3–8.9) | 6.5 (2.0–9.2) | 2.0 (0.6–5.5) | ≤ 10 (criterio) |
| \|v_rel\| al tocar, estimado [m/s] | 0.24 (0.04–0.39) | 0.30 (0.04–0.36) | 0.33 (0.11–0.37) | ≤ 0.6 (criterio) |
| \|v_rel\| al tocar, verdad [m/s] | 0.33 (0.20–0.37) | 0.34 (0.22–0.38) | 0.33 (0.23–0.37) | ≤ 0.6 (criterio) |
| \|e_xy estimado − real\| al tocar [cm] | 0.3 (0.1–0.7) | 0.2 (0.0–2.7) | 0.2 (0.1–1.3) | — |
| Resultados de los intentos | aterrizo 14, devuelto 10, tiempo 6 | aterrizo 29, devuelto 15, tiempo 16 | aterrizo 28, devuelto 2 | |

Notas sobre la receta (para no malinterpretar el vuelo):
- La **ganancia K** que da este ajuste en Gazebo (1.2 sin perturbación, 1.4–1.5 con ella) es mayor que la del escalón de actitud en Gazebo (1.0): el ajuste en lazo cerrado y la perturbación inyectada la inflan. Por eso el vuelo se compara con la columna de la simulación, no con el 1.2 del modelo; el retardo T sí coincide con el modelo.
- El **sesgo** sí recupera lo inyectado (0.072 contra 0.064 m/s²; 0.012 sin perturbación): es la métrica más directa de la perturbación.
- La **desviación** y la **correlación** están dominadas por el ruido del estimador (0.19 m/s² y 0.16 s aun sin perturbación; la perturbación inyectada tiene 1 s de correlación y la receta no la recupera): solo una diferencia grande respecto a esas columnas dice algo.
- La detección de la simulación incluye la pérdida inyectada de 5 % y los huecos del final del compromiso, que son a ciegas por diseño.

Cómo leerlo:
- **Respuesta de actitud** (solo con `--volar`: necesita los tramos en que el programa mandaba). El ajuste se hace
  en lazo cerrado y sobreestima τ y K: en Gazebo, cuya planta verdadera tiene ~42° de margen, la receta da 31° sin
  perturbación y 22–25° con ella. Por eso el informe da el margen del vuelo **junto al de la simulación con la misma
  receta**: si el del vuelo es claramente menor, la planta real es más lenta que la simulada y no conviene subir
  ganancias (con oscilación de ~0.4 Hz, `--wn-xy 0.9`). El margen absoluto requiere escalones de actitud en hover.
  En modo OBSERVAR, la respuesta sale del grabador (objetivo → actitud).
- **Perturbación horizontal:** es lo que limitó la tasa de éxito en la simulación (47 % con ella, 93 % sin ella). Si
  el vuelo da un sesgo y una desviación cercanos a la columna «sin perturbación», el modelo de la simulación es
  pesimista. El mejor dato es un hover de 60 s sobre el pad quieto con el programa observando.
- **e_xy y v_rel al tocar:** en el dron son estimados por el programa. En la simulación, el informe muestra cuánto
  difería el estimado de la verdad; esa es la incertidumbre mientras no haya motion capture.

## 7. Qué cambió desde la última versión que conocía Carlos

La última que vio Carlos fue la del 13 nov (`LEEME_REAL.md`, sección 2.6: ganancias ωn 1.0 / ζ 0.9 con integral,
descenso por radio, espera a 0.40 m). Desde entonces (detalle y cómo probar cada cosa en
`real/CAMBIOS_PARA_CARLOS.md` del repositorio):

1. **Arranque:** espera el primer ATTITUDE antes del chequeo de relojes (antes podía terminar con
   `No llega ATTITUDE` aunque llegara).
2. **Unión con la versión X-Y:** activación por el piloto con GUIDED_NOGPS y **devolución del control en ALT_HOLD**
   al perder el pad; estimador X-Y `rel`; compuertas X-Y para el compromiso (e_xy ≤ 6 cm, deslizamiento ≤ 0.20 m/s);
   tolerancia de aborto que crece con la altura; límite de inclinación para no perder el pad de la imagen. Si la
   altura del EKF no es creíble al activar, devuelve el control antes de terminar.
3. **Predicción vertical acotada sin pad** (velocidad ≤ 0.3 m/s) y **contacto por tiempo** (compromiso de más de
   ~4.1 s = contacto).
4. **Pad perdido** según la última imagen con detección (las ráfagas de MAVProxy ya no causan devoluciones falsas).
5. **Aceleración X-Y estimada acotada** a 0.5 m/s² y, a ciegas, sustituida por el trim promediado.
6. **Antes de devolver el control:** 1 s subiendo nivelado para recuperar el pad (total 1.5 s sin pad → ALT_HOLD).
7. **Mide la frecuencia de la plataforma** (`--estimador auto`, por defecto): ya no hace falta `--freq`.
8. **Sincronía por fase:** espera a 0.80 m y planea la bajada para llegar a 0.40 m en la fase buscada; baja de un
   tirón (≈ 1.6 s + ≈ 1.5 s de compromiso).
9. **Aborto lateral temprano en el compromiso** (> 7 cm mientras h > 0.20 m).
10. **Chequeo de relojes** tolerante al retraso de MAVProxy por UART.
11. **Filtro X-Y menos nervioso** (`--r-xy-escala 2`).
12. **Sincronía con ventana de ±60°** (no espera un periodo entero si está centrado).
13. **Lanzador (19 nov, esta entrega):** rechaza toda opción de simulación (también abreviada), comprueba que no
    hay verdad de terreno ni perturbaciones inyectadas, y copia la consola a `logs_real/consola_<fecha>.txt`.
    Nuevo `real/verificar_instalacion.py`. **No cambió ningún valor por defecto del control ni de `config_dron.json`.**

Ganancias horizontales sin cambio desde el 13 nov: ωn 1.0 / ζ 0.9 / Ki 0.3, margen 32.5° con la planta medida.

## 8. Limitaciones conocidas de la simulación que pueden afectar al vuelo

- **Perturbación horizontal no medida directamente:** se ajustó (sesgo 0.064 m/s² + 0.10 m/s² aleatorios, ~1 s)
  con un modelo lineal al hover del 12 nov. Con ella la simulación deriva ±10–25 cm y completa ~47 % de los
  intentos (B4); sin ella, 93 %. El dron real voló estable el 12 nov con un controlador de 15° de margen, lo que
  sugiere que planta y perturbación del modelo son pesimistas.
- **Respuesta de actitud:** el modelo (retardo 0.13 s, τ 0.20 s, inclinación ×1.2) viene de 15 s de comandos en
  GUIDED_NOGPS; Gazebo responde más rápido (τ 0.13 s, ×1.0). Se pidieron escalones de actitud en hover.
- **Sin efecto suelo, sin contacto real de las patas, sin caída de empuje con la batería; masa provisional
  (1.10 kg).** El toque y lo que pasa después sobre la plataforma en movimiento no son realistas.
- **Vibración de la cámara sin medir.** Barrido por movimiento: la exposición fija de 4 ms está en el config, sin
  verificar en la Flight Cage.
- **Los últimos centímetros son a ciegas:** el pad sale de la imagen con el lente a ~7 cm (centrado) o más arriba
  con error lateral; el compromiso no aborta por pad perdido.
- **Campo de visión corto a lo largo del dron** (41° de alto, arriba de la imagen = cola): el pad se pierde por
  ahí; en B4 los 25 casos de pad perdido fueron en la alineación, a 0.5–1.3 m.
- **El piloto de la simulación es automático:** centra con la verdad de Gazebo a ≤ 8 cm y activa al instante.
- **Plataforma ideal:** senoide pura en Z y el zigzag por defecto; la real puede tener vibración y holguras.
- **Telemetría:** el retraso de MAVProxy por UART está modelado (p95 ~170 ms) pero el modelo de barómetro y
  `vz` es una aproximación (deriva con constante de 3 s).
- **Monitor de altura:** sus umbrales salen de 4 sesiones (espuma frente a montaje rígido); sin falsas alarmas en
  43 corridas offline y en la sesión 051, pero con pocos datos.
- **La instalación y la cámara no se probaron en la Pi desde aquí;** el lanzador se probó con objetos simulados
  (`tools/probar_lanzador_real.py`) y la detección con imágenes sintéticas.

## 9. Aterrizaje en tiempo real (23 nov 2026)

**Por qué.** En los vuelos del 23 nov (sesiones 116 y 119) la sincronía por fase no sirvió: el periodo se midió
tarde o nunca, el dron esperó 16.6 s quieto a 0.8 m y bajó por el respaldo "sin sincronia en 15 s", con v_rel
al azar (−0.32 y −0.02 m/s). En un caso real (una lancha) el oleaje no es periódico: el control debe actuar sobre
el movimiento medido, sin identificar frecuencia ni fase.

**Qué hace** (`pi/scripts/aterrizaje_tiempo_real.py`, capa sobre `aterrizaje_pd_ff.py`, que no cambia: sus
sha256 de `pi/VERSION.txt` siguen valiendo):

1. **Sin modelo de frecuencia.** La Z del pad se estima con un Kalman Singer (aceleración con correlación
   exponencial, τ 1.5 s, σ_a 0.4 m/s²; `--rt-modelo-z ca` para aceleración constante). Nunca pasa al armónico.
   `EstimadorFase` sigue midiendo solo para el log.
2. **Sigue la altura relativa** h_rel = altura del dron − altura del pad. La referencia baja a 0.25 m/s
   (`--v-descend` / `--rt-v-bajada`) desde que el dron está centrado, **sin altura de espera**. Comando vertical =
   velocidad del pad (feedforward, `--rt-k-ff-vel` 1.0) + bajada + P sobre h_rel_ref − h_rel (el lazo de siempre).
3. **Ventana de contacto evaluada en cada ciclo** (50 Hz) a h_commit (0.40 m). El compromiso empieza cuando,
   en ese instante: h_rel ≤ h_commit + 5 cm; e_xy ≤ 6 cm y v_rel_xy ≤ 0.2 m/s; el pad no baja a más de 0.10 m/s
   (`--rt-vz-pad-min`) y |a_pad| ≤ 0.6 m/s² (`--rt-a-pad-max`); y la **velocidad relativa prevista al contacto**
   es ≤ 0.35 m/s (`--rt-v-contacto`). La previsión simula el compromiso desde el estado actual del Kalman (Singer
   o ca, sin periodos) con la ley del lazo y la respuesta vertical del F450 (retardo 0.3 s, τ 0.5 s:
   `--rt-retardo-z`, `--rt-tau-z`; ajustado a los vuelos del 23 nov, ~0.6–0.8 s en total). Si no se cumple, el
   dron **sostiene h_rel = h_commit siguiendo al pad** y reevalúa; no sube ni aborta. Tras 10 s esperando, el
   límite de v_rel sube 0.02 m/s por segundo hasta 0.50 m/s (`--rt-t-relajar`, `--rt-relajar`,
   `--rt-v-contacto-max`).
4. **Compromiso a 0.25 m/s** (`--rt-v-commit`; con 0.35 la v_rel prevista con el pad quieto ya es ~0.42).
   Contacto: la detección de siempre; `--rt-corte-empuje` (apagado por defecto) manda empuje 0 desde
   h_rel ≤ 3 cm (`--rt-h-corte`) para que no rebote.
5. **Seguridad sin cambios:** pad perdido → devuelve el control a ALT_HOLD; e_xy grande, altura del EKF no
   creíble, telemetría vieja y "sin ventana X-Y en 2 s" abortan como antes.
6. **Detector con anillo** (por defecto en `aterrizaje_f450.py`): pose combinada con TODOS los ArUcos visibles
   (ID 1, ID 2 y anillo 10–17, posiciones de `pad_layout_20261119.json`). Cerca del pad, cuando el ID 1 se sale por
   un borde, el anillo sigue dando el centro.
7. **Registro.** CSV del intento: columnas `rt_ok`, `rt_cod` (por qué no se abre la ventana: `alto`, `xy`,
   `pad_baja`, `pad_acel`, `v_rel`), `rt_v_rel_prev`, `rt_t_contacto_prev`, `rt_v_lim`, `rt_corte`,
   `rt_plat_aU_kf`, `rt_comp`. `resumen.csv`: `modo_aterrizaje`, `rt_n_comp`, `rt_motivo` (cada inicio de
   compromiso), `rt_t_ventana`, `rt_v_rel_prev`, `rt_t_contacto_prev`, `rt_a_pad`, `rt_vz_pad`,
   `rt_v_rel_medida`, `rt_modelo_z`.

**El modo fase sigue igual** (`dron_real.sh volar`), para comparar A/B: misma plataforma, alternar intentos.

### 9.1 Lanzar en la Pi

```bash
~/dron_real/dron_real.sh seco-rt  --etiqueta "seco rt"        # observa: no manda nada
~/dron_real/dron_real.sh volar-rt --etiqueta "osc 0.126 rt"   # vuela en modo tiempo real (con anillo)
~/dron_real/dron_real.sh volar    --etiqueta "osc 0.126 fase" # el modo anterior, para A/B
~/dron_real/dron_real.sh ver | stop | estado
```

Equivale a `python3 real/aterrizaje_f450.py --volar --tiempo-real` (o `--sync-modo tiempo_real`). Opciones:
`python3 real/aterrizaje_f450.py --help` (grupo "aterrizaje en tiempo real"). En la consola, el inicio del
compromiso dice `-> compromiso (... ventana: v_rel prevista -0.29 m/s (lim 0.35) en 1.84 s, vz_pad ..., a_pad
..., espera 0.7 s)`.

### 9.2 Validación

Prueba offline (`simulacion/tools/campana_tiempo_real.py`, sin Gazebo): pad real con anillo y el detector del
dron, todo lo medido en el F450 y respuesta vertical de ~0.8 s; el lanzador real se probó de punta a punta contra
ese mundo (aterrizó en 13.6 s; pose combinada en 433 cuadros). Resultados: `simulacion/README.md`, sección 16.

### 9.3 Si se apaga la Pi en vuelo (23 nov 2026)

**Lo que está activo:** `GUID_TIMEOUT = 1` en el Pixhawk (antes 3; se cambió el 23 nov con el dron desarmado).
Si la Pi se apaga o el control deja de mandar comandos en GUIDED_NOGPS, en 1 s el Pixhawk deja de seguir el
último comando: **queda nivelado y mantiene la altura donde esté** (no sube ni baja), en GUIDED_NOGPS. El
piloto pasa el switch a ALT_HOLD y aterriza a mano. Sin GPS el dron deriva en horizontal: corregir de inmediato.
`aterrizar.py` manda a 20 Hz, así que no le afecta. Para volver a lo de antes: `GUID_TIMEOUT 3`.

**Lo que se intentó y NO quedó activo:** `pixhawk/failsafe_pi.lua` (subir a 1.5 m sobre el punto de armado y
pasar a ALT_HOLD; el control manda HEARTBEAT de GCS a 5 Hz para que el Pixhawk sepa que la Pi vive). Funciona en
SITL (actúa 1.0 s después de perder la Pi, sube a 1.5 m y pone ALT_HOLD), pero el Pixhawk 1 solo tiene ~27 KB de
RAM libre: con `SCR_ENABLE 1` dio "Scripting: out of memory" y un PreArm que no deja armar. Se dejó
`SCR_ENABLE 0` (el archivo queda en la SD, sin cargarse). Activarlo exigiría bajar `SCR_HEAP_SIZE` (~18 KB) y
liberar RAM (p. ej. `LOG_FILE_BUFSIZE`), dejando al autopiloto con ~10 KB libres: no se hizo sin probarlo en
banco. Instalador (solo con el dron desarmado): `python3 ~/dron_real/pixhawk/instalar_failsafe.py`
[`--revisar` | `--quitar`].
