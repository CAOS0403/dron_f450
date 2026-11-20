# Resumen técnico: integración Raspberry Pi 5 ↔ Pixhawk para aterrizaje de precisión

> **Para el agente que hará la presentación.** Este documento resume el trabajo hecho entre el 16 y el 22 de octubre de 2026 en la parte de **control (SO2)** del proyecto. Todos los números son de pruebas reales. Al final hay una propuesta de estructura de diapositivas y una lista de lo que **no** se debe afirmar, porque todavía no se ha probado.

---

## 1. Contexto del proyecto

- **Proyecto:** *Mobile Drone Landing Platform* (Accurate Landing), Equipo 2, proyecto universitario (Tec de Monterrey).
- **Objetivo:** aterrizar un cuadricóptero (frame tipo F450 con Pixhawk) sobre una **plataforma móvil**: un elevador de tijera sobre una base de 8 ruedas que se mueve en X–Y con una carrera de 30 cm a 0.2–0.5 Hz.
- **Equipo:**
  - Carlos Ortiz: **control (SO2)**, autor de este trabajo.
  - Alberto Palacios: dron y visión.
  - Francisco Mayoral: plataforma.
- **Enfoque de control:** un lazo externo de posición **PD + feedforward** corre en la Raspberry Pi y le manda ángulos de roll y pitch a la Pixhawk. La Pixhawk cierra el lazo interno de actitud.

## 2. Arquitectura del sistema

```
Cámara OV9281 (mira hacia abajo, 1280x800 mono, ~60 fps)
        │  CSI
        ▼
Raspberry Pi 5 (4 GB, Debian 13)
  ├─ Detección ArUco (OpenCV, DICT_4X4_50) + solvePnP → posición del marcador (m)
  ├─ Compensación de inclinación (actitud de la Pixhawk) → error en marco nivelado
  ├─ Controlador PD + feedforward → roll/pitch deseados (limitados a ±8°)
  └─ pymavlink → SET_ATTITUDE_TARGET a 20–60 Hz
        │  USB (MAVLink)
        ▼
Pixhawk 1 con ArduCopter 4.7.1, modo GUIDED_NOGPS
  └─ Lazo interno de actitud → mezclador → 4 motores (quad X)

Telemetría y video hacia el portátil: por Ethernet (192.168.137.242) o por la red Wi-Fi propia de la Pi ("dron-pi", 10.42.0.1)
```

**Marcadores:** ID 1 de 18 cm para ver desde lejos e ID 2 de 5 cm para la parte final, de cerca. El script usa el marcador más chico que esté viendo.

## 3. Qué se hizo, paso a paso

### 3.1 Conexión Pi ↔ Pixhawk (MAVLink)
- Se identificó la controladora: **Pixhawk 1, ArduCopter 4.7.1, quad X** (`FRAME_CLASS=1`, `FRAME_TYPE=1`).
- Se instalaron **pymavlink 2.4.50** y **MAVProxy 1.8.75**. La Pi no tenía DNS, así que los paquetes se descargaron en el portátil y se copiaron.
- Se creó un **servicio que arranca solo al encender la Pi**. Espera a que se conecte la Pixhawk por USB y reparte la telemetría en tres salidas:
  - a los scripts locales (UDP 14551);
  - a Mission Planner o QGC por cable (UDP 14550);
  - a Mission Planner o QGC por la red Wi-Fi (broadcast UDP 14550).
- **Calibración de nivel de la Pixhawk:** en reposo marcaba un pitch de **−5.45°**; después de calibrar, **0.00°**.

### 3.2 Módulos de software (en `~/mav/` en la Pi)
| Archivo | Función |
|---|---|
| `fc.py` | Interfaz con la Pixhawk: heartbeat, cambio de modo, armado y desarmado, lectura y escritura de parámetros, y `send_attitude()` con SET_ATTITUDE_TARGET (cuaternión y empuje) |
| `pdff.py` | Controlador PD + feedforward y `cam_to_level()`, que convierte la posición del marcador del marco de la cámara al marco nivelado del dron usando el roll y pitch medidos |
| `precland.py` | Script completo: cámara → ArUco → PD+FF → Pixhawk, con video en vivo y registro CSV |
| `bench_test.py` | Prueba de banco de la cadena de mando con escalones de ±5° en roll y pitch |

**Ley de control** (por eje, en el marco nivelado del dron):
```
a_cmd = Kp·e + Kd·ė + a_ff            (Kp = 1.2 s⁻², Kd = 0.8 s⁻¹)
pitch = −atan(a_adelante / g)         roll = atan(a_derecha·cos(pitch) / g)
saturación ±8°, derivada con filtro paso bajo (α = 0.3)
```
- **Compensación de inclinación:** cuando el dron se inclina 5° a 1 m de altura, el marcador parece moverse unos 9 cm sin haberse movido. `cam_to_level()` corrige ese efecto. Se verificó que, con el marcador justo debajo y 5° de roll, el error calculado es 0.
- **Empuje:** con `GUID_OPTIONS=0`, el valor de empuje se interpreta como tasa de subida: 0.5 mantiene la altura y menos de 0.5 hace bajar. El script solo baja cuando el error horizontal es menor a 10 cm.
- **Si se pierde el marcador** por más de 0.3 s, el dron se nivela, mantiene la altura y el controlador se reinicia.

### 3.3 Modos de operación de `precland.py` (diseño de seguridad)
| Modo | Qué hace |
|---|---|
| **Prueba** (por defecto) | Calcula y muestra los comandos, pero **no le manda nada** a la Pixhawk |
| **Vuelo** (`--fly`) | **Nunca arma ni cambia de modo.** Solo manda comandos mientras el piloto tiene la Pixhawk en GUIDED_NOGPS desde el radio. Si el piloto cambia de modo, recupera el control al instante |
| **Banco** (`--bench --sin-helices`) | Arma sin hélices para ver la reacción de los motores. Cambia parámetros temporalmente, los respalda en un archivo y los restaura al salir, incluso si el script muere de golpe |

### 3.4 Visualización en vivo
- Video MJPEG en `http://<ip-pi>:8000` con datos encima de la imagen:
  - cruz en el centro de la imagen (lo que está justo debajo del dron);
  - **flecha de decisión** (hacia dónde quiere ir el dron) y texto como `IR ATRAS 1.1deg + DERECHA 1.7deg` o `CENTRADO`;
  - posición del marcador (adelante, derecha y altura en m), comandos, actitud medida, objetivo aceptado por la Pixhawk y batería;
  - con el dron armado, **barras de PWM de los 4 motores**.
- Cada corrida guarda un **CSV** con tiempo, error, derivada, comandos, actitud y modo. Sirve para gráficas.

### 3.5 Calibración de la cámara
- Calibración inicial (16/10): RMS de 0.26 px, fx = 1172.9.
- El enfoque se movió por accidente, así que se **recalibró** (20/10): **RMS de 0.369 px, 24 de 25 fotos usadas, fx = 1101.7**.
- La focal cambió un **6%**. Con la calibración vieja, todas las distancias habrían salido alrededor de un 6% más grandes (unos 3 cm de error a 0.5 m).

## 4. Resultados de las pruebas (sin hélices, sin vuelo)

### 4.1 Cadena de mando (bench_test, ±5°)
- La Pixhawk acepta los comandos y su objetivo interno llega a ±5.0° en unos **0.5 s**.
- El reparto entre motores es el correcto para un quad X. Por ejemplo, con roll +5 sube el lado izquierdo (M2 y M3) y con pitch +5 suben los motores de adelante (M1 y M3).

### 4.2 Signos del controlador con el marcador real (3682 muestras)
| Posición del marcador | Comando esperado | Muestras correctas |
|---|---|---|
| Adelante > 5 cm | pitch < 0 (nariz abajo) | 1447 / 1467 (**99%**) |
| Atrás > 5 cm | pitch > 0 | 1755 / 1811 (**97%**) |
| Derecha > 5 cm | roll > 0 | 2717 / 2793 (**97%**) |
| Izquierda > 5 cm | roll < 0 | 277 / 313 (88%) |

Las muestras con signo contrario no son errores. Salen mientras el marcador se movía rápido: el **término derivativo frena** el movimiento, que es lo que debe hacer un PD. Con el marcador quieto, el signo fue correcto el 100% de las veces.

### 4.3 Reacción de los motores al ArUco (banco armado, sin hélices)
- **Primer intento:** los motores se saturaron (M1 en ~1970 µs y M2 en 1167 µs) sin importar lo que pedía el ArUco. La causa es que **los integradores de la Pixhawk se acumulan** cuando el dron no puede inclinarse, porque está en el piso. Este hallazgo es útil para la presentación.
- **Segundo intento:** con los integradores en un valor mínimo temporal (0.0001, porque ArduPilot no deja armar con 0), los motores quedan parejos al nivelar (~1565 µs) y **reaccionan en la dirección correcta**:
  - roll correcto en el **99%** de las muestras y pitch en el **97%**;
  - **correlación entre el comando y la salida de los motores: 0.90 en roll y 0.83 en pitch**;
  - la diferencia entre motores es pequeña (unos ±10 µs para 1–2°) porque las ganancias son conservadoras, y en el piso la tapa una deriva de yaw de unos 65 µs.
- Al terminar, los parámetros se restauraron automáticamente: `GUID_OPTIONS=0`, `ATC_RAT_RLL_I` y `ATC_RAT_PIT_I` = 0.135, `ATC_RAT_YAW_I` = 0.018.

### 4.4 Ganancia actual (para referencia)
- 10 cm de error dan unos **0.7°** de comando. Es conservador a propósito para los primeros vuelos.

## 5. Problemas encontrados y cómo se resolvieron

| Problema | Causa | Solución |
|---|---|---|
| La Pi no aparecía en la red, o tardaba ~2 min | El DHCP del uso compartido de Windows (ICS) contestaba lento | IP fija 192.168.137.242 |
| La Pi no instalaba paquetes | Sin DNS ni HTTPS en la red | Descargar los paquetes en el portátil y copiarlos |
| No armaba: "Hardware safety switch" | El botón de seguridad de la Pixhawk estaba bloqueado | Mantenerlo presionado hasta que el LED quede rojo fijo, en cada encendido |
| Pitch de −5.4° en reposo | Nivel de la Pixhawk sin calibrar | Calibración de nivel desde la Pi |
| Distancias con un 6% de error | Se movió el enfoque de la lente | Recalibración de la cámara |
| Motores saturados en banco | Acumulación de los integradores sin movimiento | Integradores mínimos solo durante la prueba, con respaldo y restauración automática |
| La Pi se apagaba sola a veces | Probable alimentación insuficiente | Alimentación vigilada (sin caídas en las mediciones posteriores) y **ventilador** que arranca solo a 50 °C |
| Una segunda Pi 5 no arrancaba (LED con 8 parpadeos) | Falla de RAM de esa placa | Se volvió a la Pi original |
| La IP fija se perdió después de un apagón | Archivos de configuración de red vacíos por corte de luz | Se recreó la configuración de forma más robusta; apagar siempre con `sudo poweroff` |
| Siempre había que conectar el cable | No había forma de acceso inalámbrico | La Pi crea su propia red Wi-Fi **"dron-pi"**, y el cable queda como respaldo |

## 6. Estado actual

- ✅ Comunicación Pi ↔ Pixhawk estable, con un servicio que arranca solo.
- ✅ Visión ArUco calibrada y funcionando a unos 60 fps.
- ✅ Controlador PD + feedforward con compensación de inclinación, signos verificados.
- ✅ Cadena completa ArUco → Pi → Pixhawk → motores verificada en banco sin hélices.
- ✅ Video en vivo con las decisiones del controlador y registro CSV.
- ✅ Acceso inalámbrico (red Wi-Fi propia de la Pi) y por cable de respaldo.
- ⏳ **Pendiente:** primer vuelo real (hover sobre el marcador con `--fly`, sin bajar).
- ⏳ **Pendiente:** activar el failsafe por pérdida de enlace con la Pi (`FS_GCS_ENABLE` está en 0).
- ⏳ **Pendiente:** confirmar que el marcador de 5 cm (ID 2) se detecta; en las pruebas solo apareció el ID 1.
- ⏳ **Pendiente:** ajustar las ganancias en vuelo y agregar el feedforward con la aceleración real de la plataforma.

## 7. Propuesta de estructura para la presentación (10–12 diapositivas)

1. **Título:** aterrizaje de precisión sobre una plataforma móvil, parte de control (SO2).
2. **Problema:** la plataforma se mueve (30 cm, 0.2–0.5 Hz) y el dron tiene que seguirla y aterrizar encima.
3. **Arquitectura:** el diagrama de la sección 2. Dejar claro qué corre en la Pi y qué en la Pixhawk.
4. **Visión:** ArUco + solvePnP, dos marcadores (lejos y cerca), calibración (RMS de 0.369 px).
5. **Control:** la ecuación PD+FF, por qué se usa control de ángulo (GUIDED_NOGPS: no depende del GPS) y la compensación de inclinación (el ejemplo de 9 cm).
6. **Seguridad:** los tres modos del script; el piloto siempre puede recuperar el control desde el radio.
7. **Resultado 1:** cadena de mando, la Pixhawk sigue ±5° en 0.5 s.
8. **Resultado 2:** tabla de signos (97–99%) y la explicación del efecto de la derivada.
9. **Resultado 3:** motores en banco, primero saturados por los integradores y después con correlación de 0.90 y 0.83.
10. **Retos y soluciones:** la tabla de la sección 5, resumida a 4 o 5 puntos.
11. **Estado y siguientes pasos:** la sección 6.
12. **Conclusión.**

**Visuales sugeridos:** el diagrama de bloques, una captura del video en vivo con la flecha de decisión y las barras de motores, la tabla de signos y una gráfica de error contra comando a partir de los CSV de la Pi (`~/mav/logs/precland_*.csv`).

## 8. Lo que NO se debe afirmar

- **El dron todavía no ha volado con este sistema.** Todas las pruebas fueron en banco y sin hélices.
- No hay medición de la precisión de aterrizaje en cm ni pruebas con la plataforma en movimiento.
- Las ganancias (Kp = 1.2, Kd = 0.8) son iniciales, todavía no están ajustadas en vuelo.
- El feedforward está implementado en el controlador, pero todavía no recibe la aceleración real de la plataforma.
- La diferencia entre motores en banco fue pequeña (unos 10 µs). Lo que se demostró es que la **dirección** es correcta, no la magnitud que habría en vuelo.

## 9. Glosario rápido

- **ArUco:** marcador cuadrado blanco y negro que la cámara identifica y del que puede calcular la posición.
- **solvePnP:** algoritmo de OpenCV que calcula la posición 3D del marcador a partir de sus 4 esquinas en la imagen.
- **MAVLink:** protocolo de comunicación entre la Pi y la Pixhawk.
- **GUIDED_NOGPS:** modo de ArduPilot que acepta comandos de ángulo desde una computadora externa sin usar GPS.
- **SET_ATTITUDE_TARGET:** mensaje MAVLink que manda el ángulo deseado (roll, pitch, yaw) y el empuje.
- **PD + feedforward:** controlador proporcional-derivativo más un término que anticipa el movimiento de la plataforma.
- **PWM (µs):** señal que va a cada motor; 1000 es apagado y 2000 es máxima potencia.
- **Integrador (I):** parte del controlador de la Pixhawk que acumula error en el tiempo. En banco se satura porque el dron no se mueve.
