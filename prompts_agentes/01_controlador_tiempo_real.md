# Prompt para agente: control de aterrizaje en TIEMPO REAL (sin conocer la frecuencia del oleaje)

> Copia todo lo de abajo como mensaje inicial del agente. Directorio de trabajo: `~/dron_450/dron_f450` (repo git `CAOS0403/dron_f450`, rama `main`).

---

## Contexto

Somos un equipo que aterriza un dron F450 (Pixhawk + Raspberry Pi 5 con cámara OV9281 hacia abajo) sobre una plataforma que oscila en Z, usando un pad ArUco anidado (ID 1 de 18 cm con el ID 2 de 2 cm dentro). El control que vuela es **`dron_real_prueba/pi/scripts/aterrizaje_pd_ff.py`** (unas 3000 líneas), lanzado en la Pi con `real/aterrizaje_f450.py --config real/config_f450.json --volar`. Por defecto usa `--salida actitud --sync --sync-modo fase --estimador auto`.

Cómo decide hoy el aterrizaje:
- `AxisKF` / `PlatformKF`: Kalman de la plataforma. En Z empieza con el modelo `ca` (aceleración constante) y, cuando `EstimadorFase` mide el periodo (≥ 4 extremos consistentes), **cambia al modelo armónico** con esa frecuencia (`PlatformKF.z_armonico`).
- `EstimadorFase` + `--sync-modo fase` (en `Aterrizaje._lazo`, fase `descenso`): el dron baja hasta `--h-espera` y **espera** a que la fase medida permita llegar a `h_commit` en `--fase-compromiso`. Si en `--sync-max` (15 s) no lo logra, baja de todos modos (respaldo).
- `SincroContacto` (modos `subida` / `cresta`) es una alternativa que no usa la frecuencia, pero también espera un patrón (valle y luego subida).

### Lo que mostraron los vuelos reales del 23 nov 2026
Logs en `vuelos_20261123_sesion116_119/dron_real/logs_real/` (consolas `consola_*.txt`, CSV `aterrizaje_20261023_102038.csv` y `..._102335.csv`, `resumen.csv`):
- 2 aterrizajes de 2, con un RMS de altura de 3 cm y un e_xy al contacto de 4–8 cm. El control es estable (actitud comandada ≤ 6.5°).
- **La sincronía no sirvió**: en el intento 1 el periodo se midió a los 39 s (8.5 s) y en el intento 2 nunca. En los dos el dron esperó **16.6 s** quieto y bajó por el respaldo "sin sincronia en 15 s". La velocidad relativa al contacto quedó al azar (−0.32 m/s en uno y −0.02 m/s en el otro).
- Plataforma real: ~0.12–0.14 Hz, ±6–13 cm. La respuesta vertical del dron tiene ~0.3 s de retraso y una constante de ~0.8 s. La plataforma oscilante del laboratorio va a ~0.126 Hz.

### Observación del profesor (el objetivo de esta tarea)
En un caso real (por ejemplo, una lancha) el oleaje no es periódico: mezcla frecuencias, cambia de amplitud y no se puede predecir con un periodo. **El control tiene que actuar en tiempo real** sobre el movimiento medido, sin identificar frecuencia ni fase y sin esperas largas a "sincronizar".

## Tarea

Implementa un modo de aterrizaje en tiempo real y compáralo con el modo actual.

1. **Sin modelo de frecuencia.** En el modo nuevo, el Kalman de Z de la plataforma nunca pasa a armónico: usa `ca` (posición, velocidad y aceleración) con un ruido de proceso ajustable, o un modelo de tipo Singer (aceleración con correlación exponencial, `tau` ajustable), que sigue mejor un oleaje irregular. No uses `EstimadorFase` para decidir nada (puedes dejarlo midiendo solo para el log).
2. **Seguimiento de la altura relativa.** La variable controlada es `h_rel = altura del dron − altura del pad`. La referencia `h_rel_ref` baja a `v_bajada` constante (por ejemplo 0.2–0.3 m/s, parámetro) desde que el dron está centrado. El comando vertical es: velocidad estimada del pad (feedforward, ya existe `k_ff_vel` / `k_ff_acc`) + `v_bajada` + PD sobre `h_rel_ref − h_rel`. El dron acompaña a la plataforma mientras baja; **no hay altura de espera**.
3. **Ventana de contacto evaluada en cada ciclo** (en lugar de `--sync-modo fase`). El compromiso final empieza cuando, en ese instante, se cumple todo esto:
   - `h_rel ≤ h_commit`, el dron centrado (`e_xy ≤ commit_tol_xy`) y la velocidad relativa XY baja;
   - el pad no está bajando rápido (`vz_pad ≥ −umbral`) y su aceleración estimada es baja (zona "tranquila");
   - la velocidad relativa vertical prevista al contacto, calculada con el estado ACTUAL del Kalman y un horizonte igual a la duración del compromiso (~1 s, propagando el modelo `ca` o Singer, sin periodos), queda por debajo de `v_contacto_max` (parámetro, ~0.3–0.4 m/s).

   Si no se cumple, el dron **sostiene `h_rel` a `h_commit` siguiendo al pad** y reevalúa en el siguiente ciclo; no aborta ni sube. Conserva los abortos de seguridad que ya existen (pad perdido, e_xy grande, altura del EKF no creíble, telemetría vieja).
4. **Contacto:** conserva la detección de contacto actual. Agrega una opción para bajar el empuje de inmediato al detectarlo, para que el dron no rebote con la plataforma.
5. **Selección del modo.** Agrega, por ejemplo, `--sync-modo tiempo_real` (o `--modo tiempo_real`) y, en `real/aterrizaje_f450.py` / `pi/dron_real.sh`, una manera de elegirlo. El modo actual (`fase`) tiene que seguir funcionando igual, para poder hacer comparaciones A/B.
6. **Registro.** Agrega al CSV y al resumen: el motivo de cada inicio de compromiso, el tiempo esperado en la ventana, `v_rel` prevista y medida al contacto, y la aceleración estimada del pad.

## Restricciones importantes
- **No edites los archivos originales del paquete** `dron_real_prueba/` cuyos sha256 están en `dron_real_prueba/pi/VERSION.txt` (incluido `pi/scripts/aterrizaje_pd_ff.py`). Pon el cambio en una capa aparte: un script nuevo, por ejemplo `pi/scripts/aterrizaje_tiempo_real.py`, que importe o subclasee `aterrizaje_pd_ff.py` (`Aterrizaje`, `PlatformKF`, etc.), o una copia renombrada si no queda otra. Al final, verifica que los sha256 de VERSION.txt sigan valiendo (`cd dron_real_prueba/pi && sha256sum -c` con las líneas correspondientes).
- La copia de simulación está en `simulacion/scripts/aterrizaje_pd_ff.py` (lee `simulacion/CLAUDE.md`, que tiene las reglas de realismo de la simulación) (difiere un poco de la de la Pi). El modo nuevo debe poder correrse en Gazebo/SITL y en la prueba offline (`simulacion/tools/prueba_offline.py`, sección 9 del README de ese paquete).
- Python 3 de la Pi (Bookworm/Trixie, numpy, OpenCV). OpenCV en la laptop solo está en `~/venv_sitl`.
- No vueles ni te conectes a la Pi. No hagas push sin que el usuario lo pida.

## Cómo validar
1. Prueba offline o Gazebo con plataforma senoidal a 0.126 Hz ±6 cm (como el laboratorio) y con movimiento irregular: `oscilar_plataforma.py --perfil aleatorio` o el perfil de oleaje que está preparando otro agente (ver `prompts_agentes/02_simulacion_oleaje.md`, opción `--perfil oleaje`).
2. Corre N ≥ 20 por condición y modo (`fase` contra `tiempo_real`) y compara con `tools/comparar_resumen.py`: tasa de éxito, tiempo hasta el contacto, |v_rel| al contacto (media y p95), e_xy al contacto y número de abortos.
3. Criterio de éxito: con oleaje irregular, el modo nuevo aterriza con igual o mayor tasa de éxito, en **menos tiempo** (sin esperas de 15 s) y con un p95 de |v_rel| ≤ 0.4 m/s. Con la senoide no debe empeorar de forma notable.
4. Entrega un resumen corto (en español) con la tabla de resultados, los parámetros elegidos y cómo lanzar el modo nuevo en la Pi. Documenta en el README del paquete una sección "Aterrizaje en tiempo real".
