# Brief para preparar una presentación: avance técnico de visión y control

**Para el agente que recibe este archivo:** tu tarea es hacer una presentación sobre el trabajo técnico que se hizo en el proyecto. Aquí tienes el contexto, lo que se hizo con sus números reales, lo que falta y qué no se debe afirmar. Si algo no está en este documento, pregúntale a Carlos antes de inventarlo.

- **Quién presenta:** Carlos Alfredo Ortiz Salazar, responsable de *Control (SO2)*. Tiene que poder contestar preguntas del profesor, así que la presentación debe explicar el *por qué* de cada decisión, no solo el *qué*.
- **Idioma:** los reportes anteriores del equipo están en **inglés**. Confirma con Carlos si esta presentación también va en inglés.
- **Estilo:** su último *Progress Report* era 16:9, con fondo azul marino oscuro (#13202B) en portada y cierre, fondo crema en el resto, acentos naranja (#C2541F) y tipografía geométrica sin serifa. Un título-afirmación por diapositiva ("The camera is calibrated and verified"). Conviene mantener esa línea.
- **Archivos de referencia** (en la laptop de Carlos):
  - `C:\Users\alfre\Downloads\carrera\Accurate Landing · Progress Report.pdf`: el reporte anterior. Sirve de plantilla visual y tiene la tabla de hitos.
  - `C:\Users\alfre\Downloads\Lab Session Progress – Mobile Drone Landing Platform.pdf`: fotos del dron y de la plataforma (págs. 3–4).
  - `C:\Users\alfre\Downloads\ID1.pdf`, `ID2.pdf`: los marcadores ArUco usados.

---

## 1. El proyecto en una frase

**"Camera-based accurate landing of a multirotor on oscillating platforms"**: un cuadricóptero aterriza de forma autónoma sobre una plataforma que se mueve (arriba/abajo y en X–Y). Para lograrlo usa una cámara, marcadores ArUco, una Raspberry Pi y un Pixhawk.

- **Equipo:** Alberto Palacios Treviño (dron y visión), Carlos Ortiz Salazar (control), Francisco Mayoral Valenzuela (plataforma).
- **Materia:** Design and Implementation of Mechatronic Systems (Gpo 501), Tecnológico de Monterrey, otoño 2026.
- **Objetivos:**
  - **SO1, rastrear la plataforma:** ArUco estima posición, orientación y movimiento vertical.
  - **SO2, compensar el movimiento:** controlador PD + feedforward que sigue la oscilación durante el descenso.
  - **SO3, probarlo en vuelo:** plataforma física y medición de precisión, latencia y tasa de éxito en la Flight Cage.
- **Plataforma:** tijera de PVC con actuador lineal para el movimiento vertical y una base de 8 ruedas para X–Y. Meta: carrera de 30 cm a 0.2–0.5 Hz.
- **Fecha límite:** borrador del paper el 4 de diciembre.

## 2. Hardware

| Componente | Detalle | Por qué |
|---|---|---|
| Cámara | **Inno-Maker CAM-OV9281RAW-V2**, 1 MP (1280×800), **monocromática**, **global shutter**, hasta 144 fps a 1280×800 y ~300 fps a 640×400 | Global shutter: la vibración y el movimiento del dron no deforman la imagen (con rolling shutter sí). Mono: ArUco solo necesita gris y gana sensibilidad. Muchos fps: menor latencia. |
| Computadora a bordo | **Raspberry Pi 5**, Debian 13, puerto CSI cam0 | Hace la visión y el lazo externo de control |
| Controlador de vuelo | **Pixhawk 1** con **ArduCopter 4.7.1**, cuadricóptero en X | Estabilización y lazo interno de roll/pitch |
| Enlace Pi ↔ Pixhawk | USB y protocolo **MAVLink** (pymavlink + MAVProxy) | Estándar abierto de ArduPilot |
| Marcadores | ArUco **DICT_4X4_50**: **ID 1 de 18 cm** e **ID 2 de 5 cm** (cuadro negro, medidos con regla) | El grande se ve desde lejos; el chico sirve para la etapa final |

## 3. Arquitectura (sirve para un diagrama)

```
Cámara OV9281 ─CSI─► Raspberry Pi 5 ─MAVLink/USB─► Pixhawk (ArduCopter) ─► ESCs ─► motores
                      │                              lazo interno roll/pitch
                      │ 1. Detección ArUco             (estabilización, ya existe)
                      │ 2. Pose 3D (solvePnP)
                      │ 3. Compensar la inclinación del dron
                      │ 4. Lazo externo PD + feedforward ─► ángulos roll/pitch de referencia
                      └─► video de depuración por Wi-Fi/Ethernet (navegador)
```

**Lazo en cascada** (el diseño del pizarrón): el *lazo externo de posición* corre en la Pi y produce ángulos de roll/pitch. El *lazo interno de actitud* ya lo trae el Pixhawk. La Pi los manda con el mensaje `SET_ATTITUDE_TARGET` en el modo **GUIDED_NOGPS**.

**Por qué esta opción y no otras:**
- *Aterrizaje de precisión nativo de ArduPilot (`LANDING_TARGET`):* no usa el controlador propio y no está pensado para seguir una plataforma que oscila.
- *Mandar velocidades (`GUIDED`):* el Pixhawk necesitaría saber su propia posición (GPS o flujo óptico), y en interiores no hay.

## 4. Lo que se hizo, con resultados

### 4.1 Puesta en marcha de la cámara (16 oct)
- Se habilitó el driver del sensor en la Pi 5 (`dtoverlay=ov9281`). La cámara quedó detectada en los modos RAW8/RAW10 indicados arriba.
- Se instaló OpenCV 4.10 (con ArUco) y se hizo un detector que **transmite el video al navegador** (MJPEG por HTTP), con los marcadores dibujados. Sirve para depurar sin monitor.
- Primer video: unos 28 fps a 1280×800, con la configuración por defecto, sin optimizar.

### 4.2 Detección ArUco: cómo funciona (para explicarlo)
1. Umbral adaptativo → contornos → candidatos de 4 lados.
2. Se quita la perspectiva de cada candidato y se lee la cuadrícula de 4×4 bits.
3. El patrón se compara con el diccionario en sus 4 rotaciones → **ID**.
4. Las esquinas se refinan a nivel subpíxel → **4 esquinas en píxeles**, en orden fijo.

### 4.3 Calibración de la cámara: la historia vale una diapositiva
La calibración da la distancia focal (fx, fy), el centro óptico (cx, cy) y la distorsión del lente. Sin ella no se pueden convertir píxeles a metros. Se hizo con un tablero de ajedrez de 9×6 esquinas internas y cuadros de 25 mm.

| Intento | Error RMS | Problema / solución |
|---|---|---|
| 1 y 2 | **6.4 px** (malo) | cx salió en 80 px cuando debía estar cerca de 640. Causas: (a) se capturaba con el tablero en movimiento y la exposición de 16 ms barría las esquinas; (b) no se descartaban fotos malas; (c) el lente estaba desenfocado. |
| Corrección | — | Captura **solo con el tablero quieto**, detector subpíxel más preciso (`findChessboardCornersSB`), **descarte automático de fotos atípicas**, medidor de enfoque en pantalla, detección a resolución completa y fotos guardadas para recalcular. **Validado con imágenes sintéticas de una cámara conocida:** recuperó fx = 899.6 contra 900 real, con RMS 0.04 px. |
| 3 (16 oct) | **0.26 px** (bueno) | fx = 1173, fy = 1171, cx = 667, cy = 426 (centro esperado 640, 400). Campo de visión horizontal de unos 57°. |
| 4 (20 oct) | **0.37 px** (bueno) | Recalibración porque el enfoque se movió por accidente. fx ≈ 1101. **Es la calibración vigente.** |

**Lección:** una cámara se calibra a la distancia que sea cómoda (30–60 cm). La calibración mide el lente, no la distancia. Lo que sí se fija a la distancia de vuelo es el **enfoque**, y si se mueve hay que recalibrar.

### 4.4 Estimación de pose 3D
- Con las 4 esquinas, el tamaño real del marcador y la calibración, `cv2.solvePnP` (método `IPPE_SQUARE`, hecho para cuadrados planos) da la **posición x, y, z en metros** y la **rotación (yaw)** del marcador respecto a la cámara.
- **Verificación sintética:** marcadores renderizados en posiciones conocidas (1 m con yaw 30°, 2.5 m con yaw −45°, 0.6 m). **Error menor al 1 %** en distancia y yaw exacto.
- **Verificación real:** Carlos comparó con cinta métrica y "sí dio", pero **no se registraron números**. Si la presentación necesita una cifra de precisión real, hay que medirla primero.
- **Estrategia de dos marcadores:** cuando se ven los dos, se usa el más chico (más preciso de cerca); si no, el grande. Así se cubre todo el rango de alturas.

### 4.5 Integración Pi ↔ Pixhawk (20 oct)
- La Pi se comunica con el Pixhawk por MAVLink. Un servicio del sistema (MAVProxy) arranca solo y reparte la telemetría al programa de control y a la estación de tierra en la laptop.
- Se configuró el modelo del dron (cuadricóptero en X) y se **calibró el nivel** del Pixhawk: el pitch en reposo pasó de −5.4° a 0°.

### 4.6 Controlador (20 oct)
Código en la Pi:
- `fc.py`: interfaz con el Pixhawk; envía `SET_ATTITUDE_TARGET`.
- `pdff.py`: **PD + feedforward**, con **compensación de inclinación**. Cuando el dron se inclina, la cámara también, y el marcador "se mueve" en la imagen aunque no se haya movido; se corrige con la actitud medida por el Pixhawk.
- `precland.py`: junta visión, compensación, controlador y envío. Guarda un log CSV de cada corrida.

**Seguridad por diseño:**
- El programa **nunca arma el dron ni cambia de modo** por sí mismo.
- Solo envía comandos mientras el piloto lo puso en GUIDED_NOGPS desde el radio. El piloto recupera el control al instante cambiando de modo.
- Sin la opción `--fly`, solo calcula y no envía nada.

### 4.7 Pruebas en banco, sin hélices (20 oct)
- **Prueba de signos:** marcador movido hacia adelante → pitch < 0; hacia la derecha → roll > 0. Correcto en **~97 % de las muestras**; las excepciones vienen del término derivativo mientras el marcador se movía.
- **Ganancia por defecto:** unos 0.7° de inclinación por cada 0.1 m de error.
- **Prueba con motores armados (sin hélices):** las direcciones de los motores fueron correctas (roll 99 %, pitch 97 %). La diferencia entre motores fue pequeña (~10 µs) frente a la deriva de yaw (~65 µs), así que la prueba se dejó ahí.
- En las pruebas de banco **solo se detectó el ID 1**; el ID 2 no se ha probado en esa configuración.
- El video de depuración muestra la flecha de decisión, los comandos, la actitud, la batería y barras de los motores.

### 4.8 Infraestructura y problemas resueltos
- **Alimentación:** la Pi se apagó sola mientras transmitía video. Se sospechó de la fuente y se **agregó un ventilador** (arranca a 50 °C).
- **Una segunda Pi 5 salió defectuosa** (falla de memoria SDRAM, nunca arrancó). Se regresó a la original con la misma tarjeta SD.
- **Red:** la Pi crea su propia red Wi-Fi (`dron-pi`), así que se puede monitorear sin cable; la telemetría y el video llegan por ahí. El cable Ethernet sigue como respaldo.

## 5. Estado de los hitos (propuesta, Carlos debe confirmar los %)

| Hito | Antes (reporte de oct.) | Ahora |
|---|---|---|
| M1.1 Cámara, Pi y Pixhawk integrados | 60 % | Enlace MAVLink funcionando, cámara montada, red inalámbrica. **Casi completo.** Falta confirmar la prueba de telemetría de 10 minutos. |
| M1.2 Pose ArUco a bordo | 35 % | Detección y pose funcionando y validadas sintéticamente. La meta era ≥15 Hz y se observaron ~28 fps con video. **Casi completo.** Falta medir la precisión real con números. |
| M1.3 Estimación del movimiento de la plataforma | 0 % | **No iniciado** (estimar la velocidad de la plataforma para el feedforward). |
| M2.1 Controlador PD + feedforward | 5 % | **Implementado y probado en banco** (signos correctos). Falta sintonizar en vuelo. |
| M2.2 Hover sobre la plataforma | 0 % | **No iniciado.** |
| M3.2 Pruebas en la Flight Cage | 0 % | **No iniciado.** |

## 6. Próximos pasos y riesgos
1. Medir la precisión real de la pose contra cinta métrica (tabla medido vs. real).
2. Estimar el movimiento de la plataforma (M1.3) para alimentar el feedforward.
3. Primer vuelo en hover con la Pi enviando comandos y una sola persona al radio. Abortar si se pierde el marcador por más de 2 s.
4. Probar la transición del marcador grande al chico.
5. Asegurar la alimentación de la Pi en el dron con un regulador de 5 V y al menos 5 A desde la batería: un apagado en el aire es el riesgo principal.

## 7. Lo que NO se debe afirmar
- **No ha habido vuelos con el controlador.** Todo lo de control es en banco y sin hélices.
- No hay cifras de precisión **reales** de la pose, solo sintéticas (<1 %).
- No se ha hecho ningún aterrizaje sobre la plataforma en movimiento.
- Los ~28 fps se midieron con el video activado y la configuración por defecto; no son el máximo del sistema.

## 8. Preguntas probables (para las notas del presentador)
- **¿Por qué ArUco y no QR?** Es más rápido y robusto a distancia y rotación, y sus 4 esquinas dan la pose 3D. El QR guarda más datos, pero es lento y frágil para esto.
- **¿Cómo mide la distancia con una sola cámara?** Conoce el tamaño real del marcador. Con la calibración, el tamaño aparente en píxeles se convierte en metros (solvePnP).
- **¿Por qué dos marcadores?** De cerca, el grande ya no cabe en la imagen y el chico es más preciso.
- **¿Por qué global shutter?** Para que la vibración no deforme la imagen y la pose.
- **¿Qué pasa si la Pi falla?** El Pixhawk sigue estabilizando el dron y el piloto retoma el control con un switch del radio.
- **¿Por qué no usar el aterrizaje de precisión de ArduPilot?** No sigue una plataforma que oscila y no permitiría validar el controlador propio (SO2).

## 9. Estructura sugerida (unas 10–12 diapositivas)
1. Portada
2. Recordatorio del problema y los objetivos SO1–SO3 (breve)
3. Arquitectura del sistema (diagrama de la sección 3)
4. Hardware y por qué esta cámara
5. Detección ArUco y pose 3D (cómo funciona)
6. Calibración: de 6.4 px a 0.26 px (la historia y la lección)
7. Validación de la pose (sintética <1 %; la real está pendiente)
8. Controlador en cascada PD + FF y compensación de inclinación
9. Pruebas en banco: signos correctos, seguridad por diseño
10. Problemas resueltos (energía, Pi defectuosa, red)
11. Estado de los hitos (tabla antes/ahora)
12. Próximos pasos, riesgos y cierre
