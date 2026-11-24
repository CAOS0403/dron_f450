# Análisis de los vuelos 256 y 257 (grabador sesion_092 y sesion_093)

Datos: `bin/256.bin`, `bin/257.bin` (Pixhawk) y `grabador/sesion_09{2,3}` (Pi). Los tiempos son segundos
del log de la Pixhawk. Los CSV de `mav/` **no son de estos vuelos** (uno está vacío y el otro nunca entra
a GUIDED_NOGPS), así que no hay log del lado del Pi: lo que mandó el Pi se lee del mensaje `GUIA` de la
Pixhawk. El límite de ±10° de los comandos y la bajada final a 0.15 m/s coinciden con `aterrizar.py`
(`--max-deg-cerca 10`, `--v-toque 0.15`). El otro control (`dron_real`) limita a 8°.

Gráficas: `vuelo_256.png`, `vuelo_257.png`, `vuelo_257_crash.png`.

## Timeline de controles

### Vuelo 1 (log 256): aterrizó bien
| t (s) | Quién | Qué |
|---|---|---|
| 116.0 | — | La Pixhawk empieza a recibir la radio (PPM) |
| 119.8 | Piloto | Arma con el switch CH6 (STABILIZE), no despega |
| 129.7 | Piloto | Desarma |
| 133.5 | Piloto | Vuelve a armar y despega en STABILIZE |
| 138.7 | Piloto | CH5 al centro → **ALT_HOLD** (sube a ~1.7 m) |
| 145.5 | Piloto | CH5 a la derecha → **GUIDED_NOGPS**: manda el Pi (47 Hz). Gas al centro (1459–1509) |
| 145.5–189.7 | Pi | **44 s** siguiendo el pad: roll y pitch oscilan hasta ±10°, sube 22 veces |
| ~185 | Pi | Últimos 4 s: baja a −0.15/−0.18 m/s nivelado (FINAL/TOQUE) |
| 189.7 | Pi | Pide **LAND** (Rsn=2, comando MAVLink) |
| 191.5 | Pixhawk | Detecta suelo y **desarma sola** |
| 195.2 / 195.7 | Piloto | CH5 a ALT_HOLD y luego a STABILIZE |

### Vuelo 2 (log 257): crash
| t (s) | Quién | Qué |
|---|---|---|
| 121.7 | Piloto | Arma y despega en STABILIZE |
| 127.6 | Piloto | **ALT_HOLD** |
| 132.7 | Piloto | **GUIDED_NOGPS**: manda el Pi (44 Hz). Gas al centro (1539–1575) |
| 132.7–203.7 | Pi | **71 s** siguiendo el pad: oscila ±10° casi todo el tiempo, sube 48 veces, **nunca empieza a bajar** |
| **203.7** | **Pi** | **Deja de mandar TODO**: los comandos y también la telemetría (0 paquetes/s desde el Pi). El grabador también se corta (~203 s). El Pi se apagó o se colgó, o se cortó el cable TELEM2 |
| 203.7–205.0 | Pixhawk | Sigue con el último comando del Pi (pitch +7.8°, roll −3.7°) porque `GUID_TIMEOUT` = 3 s: el dron se va hacia atrás |
| 204.6–205.0 | Piloto | CH5 a la izquierda → **STABILIZE**, y **al mismo tiempo el gas sube de 1540 a 2000 (100 %)** |
| 205.0–205.5 | Motores | 100 %, 17–21 A, el voltaje cae a 9.8 V, sube a 1.6 g |
| **205.5** | Motores | **La corriente cae de 17 A a 0.6 A con los motores pedidos a fondo**: dejan de empujar. El dron cabecea a +78° y cae |
| 206.7 | — | Golpe (~4 g). Termina **boca abajo** (roll 178°) |
| 207.0 | Piloto | Baja el gas |
| 209.7 | Pixhawk | `Crash: Disarming: AngErr=178>30` → desarma |

## 1. Por qué oscila tanto

- **La oscilación la manda el Pi, no la Pixhawk.** La Pixhawk sigue bien lo que se le pide: el error entre
  la actitud pedida y la real es de 1.0–1.5° RMS, y los PID de rate tienen errores bajos. En las gráficas,
  la línea punteada (lo que pide el Pi) y la línea continua (la actitud real) se enciman.
- **Los comandos del Pi oscilan a ~0.65 Hz** (periodo ~1.5 s), con ±4–7° de desviación típica y picos
  que llegan al límite de 10°. Llegan al límite el 4 % del tiempo en el vuelo 1 y el 10 % en el vuelo 2.
  Es un ciclo límite del lazo cámara → posición → inclinación.
- **Causa más probable: demasiado retraso para las ganancias que tiene cerca del pad**
  (`--kp-cerca 2.5`, `--kd-cerca 2.0`, `--max-deg-cerca 10`).
  - Con un PD así sobre un doble integrador, el lazo se vuelve inestable con unos **0.45 s de retraso total**.
  - El retraso real se acerca a eso:
    - cámara y detección (~30–50 ms);
    - la actitud que llega por MAVProxy "en ráfagas" (p95 ~170 ms, máx ~300 ms, según `config_f450.json`);
    - la respuesta de actitud de la Pixhawk (`ATC_INPUT_TC` 0.1 + `ATC_ANG_*_P` 4.5, unos 0.2 s).
  - Además, si la actitud usada para nivelar la imagen (`cam_to_level`) llega vieja, cada inclinación
    produce un error falso de posición de `altura × tan(error de ángulo)`, que realimenta la oscilación.
- Sin el CSV de `aterrizar.py` de estos vuelos no se puede ver el error en cámara para confirmarlo. Hay
  que traer los logs correctos (`~/mav/logs`, ordenados por número de sesión y no por hora).
- Vibraciones bien: VIBE de 11–16 m/s² de media, máximo 30, 0 clipping. No hay notch (`INS_HNTCH_ENABLE` 0),
  pero no parece ser la causa.

## 2. Por qué tarda tanto en aterrizar

- **No baja.** La velocidad vertical que pide el Pi promedia **−0.03 m/s (vuelo 1) y −0.01 m/s (vuelo 2)**.
  El dron se queda flotando a la altura de SEGUIR.
  - Vuelo 1: el Pi pidió bajar más de 0.1 m/s solo el 28 % del tiempo. El vuelo 2 solo el 9 %.
  - En el vuelo 2 hubo 48 subidas de más de 0.15 m/s: REENGANCHAR o "el pad se alejó, sube".
- `aterrizar.py` solo pasa de SEGUIR a FINAL tras 0.5 s seguidos con error < 6 cm y velocidad relativa
  < 0.15 m/s. Con oscilaciones de ±10° (unos ±0.5 m/s de vaivén) eso casi nunca se cumple.
  - En el vuelo 1 solo pasó cuando la oscilación bajó a ±1° (los últimos ~8 s), y ahí bajó y aterrizó.
  - En el vuelo 2 nunca se calmó.
- En modo `osc` hay esperas extra (hasta 15 s al estimador y hasta 3 s a la fase del pad). Suman, pero lo
  que domina es la oscilación.
- **Arreglar la oscilación arregla también el tiempo de aterrizaje.**

## 3. Por qué perdió el control en el vuelo 2

Fueron tres cosas en cadena:

1. **El Pi se murió a los 203.7 s.** Se cortaron a la vez los comandos, la telemetría y el grabador.
   - La Pixhawk se quedó con el último comando (pitch +7.8°) hasta 3 s (`GUID_TIMEOUT`), así que el dron
     empezó a irse hacia atrás.
   - Causas posibles: alimentación del Pi (BEC o regulador, batería baja con caídas de voltaje), cable o
     conector TELEM2, o un cuelgue.
   - Revisar en el Pi, en el siguiente arranque, `journalctl -b -1` y `vcgencmd get_throttled`. Si el
     journal del arranque anterior termina de golpe sin apagado, fue la alimentación.
2. **Al tomar el mando, el gas se fue al 100 %.** El piloto pasó a STABILIZE (bien), pero en el mismo
   instante subió el gas de 1540 a 2000. En STABILIZE el gas es directo, así que fue a motores a fondo.
3. **A los 0.5 s de ir a fondo, los motores dejaron de tomar corriente** (17 A → 0.6 A con PWM a 1970).
   El empuje medido cayó a ~0 y el dron cabeceó a 78°. Eso no lo hace el control: los ESC o la alimentación
   cortaron.
   - Lo más probable es un **corte de los ESC por bajo voltaje o un desync** al pasar de golpe de 55 % a 100 %.
   - La batería estaba baja y débil: 11.5 V en reposo, que con 12 A cae a 10.1 V (3.37 V por celda) y con
     21 A a 9.8 V. Eso es mucha resistencia interna para una 3S de 2200 mAh.
   - Revisar el conector de la batería y la distribución de potencia, sobre todo si el Pi se alimenta del
     mismo lado.

## Recomendaciones

1. **Antes de volar otra vez: batería cargada y en buen estado** (más de 12.4 V en reposo). Hay que revisar
   también el conector y los cables de potencia, y cómo se alimenta el Pi. Con esta batería, cualquier
   golpe de gas puede causar el mismo corte.
2. **Cambiar la posición baja de CH5 (`FLTMODE1`) de STABILIZE a ALT_HOLD.** Así, al cancelar con la
   perilla, el gas al centro mantiene la altura y no hay salto. STABILIZE se puede dejar en otra posición
   o en otro switch.
   - Si el Pi se muere, el dron debería pasar solo a ALT_HOLD, y eso no lo hace el script.
   - Opción: bajar `GUID_TIMEOUT` a 1 s para que se nivele antes.
3. **Bajar las ganancias cerca del pad.** Por ejemplo `--kp-cerca 1.5 --kd-cerca 1.2 --max-deg-cerca 7`,
   probado primero en `sim_aterrizaje.py` con un retraso de 0.3–0.4 s.
   - Medir el retraso real de la actitud: cambiar MAVProxy por mavlink-router, como ya sugiere la nota de
     `config_f450.json`.
4. **Que `traer_ultimos_vuelos.sh` traiga el CSV correcto.** Hoy elige por la hora del archivo, que en el Pi
   está mal. Sin ese CSV no se ve el error en cámara ni la fase de `aterrizar.py`.
