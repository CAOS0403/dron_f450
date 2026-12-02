# Arduino de la plataforma (oleaje vertical + zig-zag XY)

| Carpeta | Qué es |
|---|---|
| `original/oleaje_arduino_v2/` | Versión del 10 nov: solo la polea (stepper + A4988, banda GT2), onda senoidal, carrera de 230 mm. |
| `original/plataforma_oleaje_zigzag/` | Código que corría en la plataforma hasta el 23 nov: polea con 1/3 de la carrera (~77 mm de banda) + 4 motores TT en zig-zag (2 L298N, PWM común en el pin 6). Es el de los vuelos 116/119 (0.126 Hz medidos con la cámara). |
| `plataforma_oleaje_zigzag_max/` | Versión del 23 nov: TT a PWM 255 en todo y la polea a la máxima velocidad que se sigue limpia (frecuencia fija ~0.47 Hz). |
| `plataforma_oleaje_zigzag_barrido/` | Igual que `max`, pero la frecuencia varía en un barrido fijo 0.20 → 0.50 → 0.20 Hz (pasos de 0.05 Hz, un ciclo por frecuencia, ~37 s y se repite). Cambia en el extremo de arranque, sin saltos. Imprime cada cambio por serial. Tope de pulsos 180 µs (pico a 0.50 Hz = 87 % del tope). |
| `plataforma_oleaje_zigzag_azar/` | **Versión nueva (23 nov, cargada en el Arduino):** igual que `barrido`, pero en cada ciclo la frecuencia es al azar entre 0.20 y 0.50 Hz (pasos de 0.01). Semilla del ruido de A5 (libre): cada encendido da otra secuencia. Cambia en el extremo de arranque e imprime cada frecuencia por serial. |

## Qué cambia en la versión `max`

| | Original | Max |
|---|---|---|
| PWM motores TT (recta / giro) | 230 / 255 | **255 / 255** (rampa de 300 ms al arrancar cada tramo) |
| Micropasos | 16 | **8** |
| Tope de pulsos | 2500 pasos/s (400 µs) | **5000 pasos/s (200 µs)** |
| Pico de la onda | 100 % del tope | 90 % del tope |
| Motor de la polea | 47 rpm | 188 rpm |
| Periodo de la onda | 7.71 s (0.130 Hz) | **2.14 s (0.467 Hz)** |
| Velocidad / aceleración pico de la banda | 31 mm/s, 0.03 m/s² | 112 mm/s, 0.33 m/s² |
| Seguimiento de la onda (simulación en PC*) | error RMS 6.5 mm, máx. 11.4 mm | error RMS 1.7 mm, máx. 3.6 mm |

\* Compilado en la PC con funciones de Arduino simuladas (vuelta de `loop` ~60 µs y `cos()` ~120 µs, como en un AVR a 16 MHz). En la original, el `cos()` en cada vuelta y pedir el 100 % del tope hacen que el motor se quede atrás (la onda sale aplanada y con retraso). La versión max calcula la onda una vez por ms y deja un 10 % de margen. **No se ha probado en el hardware.**

## Cómo cargarla y probarla
1. Abrir `plataforma_oleaje_zigzag_max/plataforma_oleaje_zigzag_max.ino` en el IDE de Arduino y cargarlo (mismos pines y mismo cableado que la original).
2. Antes de energizar, poner la mesa en el extremo de arranque (la posición 0), igual que antes.
3. Monitor serial a 115200: imprime el periodo, la frecuencia, la velocidad y aceleración pico y el PWM de los TT.
4. Primera prueba **sin el dron**, con alguien junto a la plataforma: si el motor zumba, vibra o **pierde pasos** (la mesa ya no regresa al mismo extremo: el cero se corre y puede llegar al tope), apagar y subir `INTERVALO_MIN_US` (250 → ~0.37 Hz; 400 con `MICROPASOS = 16` es lo de antes).
5. Medir la frecuencia real con la cámara del dron (`dron_real.sh seco` con el pad oscilando) y anotarla en la `--etiqueta` de los vuelos.

Nota para el control del dron: a 0.47 Hz el pad sube y baja ~3.6 veces más rápido que en los vuelos de hoy. La respuesta vertical del dron (~0.3 s de retraso y ~0.8 s de constante) queda más justa: hay que probar primero en `seco`.
