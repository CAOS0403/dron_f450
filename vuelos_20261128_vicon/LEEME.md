# Vuelos del 28 nov 2026: gráficas y animación

Datos: los 5 rosbag2 de `crudos/tmp_bags.zip`. Tienen dos tópicos Vicon a 100 Hz:
- `/vicon/chespi_dron/chespi_dron`: el dron.
- `/vicon/chespi_base/chespi_base`: la plataforma con oleaje.

## Contenido

| Carpeta / archivo | Qué es |
|---|---|
| `graficas/vueloN_resumen.png` | Por vuelo: altura (dron, plataforma, relativa), error horizontal, vista superior y trayectoria 3D |
| `graficas/vueloN_descenso.png` | Últimos 18 s: altura y error horizontal, con el instante de contacto marcado |
| `graficas/comparativa_error_seguimiento.png` | Diagramas de caja del error horizontal por vuelo, con el RMS |
| `graficas/comparativa_metricas.png` | Barras: error RMS, % del tiempo con error < 20 cm y error al contacto |
| `graficas/comparativa_posicion_relativa.png` | Posición del dron respecto al centro de la plataforma en los 5 vuelos |
| `graficas/comparativa_descenso.png` | Altura relativa en el descenso, alineada al instante de contacto |
| `graficas/oleaje_plataforma.png` | 40 s del movimiento vertical de la plataforma e histograma de su velocidad vertical |
| `graficas/tabla_metricas.csv` | Todas las métricas en tabla |
| `animacion/aterrizaje_barco_vuelo3.mp4` / `.gif` | Animación con datos reales: la plataforma es un barco con oleaje y el dron aterriza en él (20 s) |
| `scripts/` | `leer_bags.py` (bag → .npz), `graficas.py`, `animacion_barco.py`, `comun.py` |
| `datos/` | Un `.npz` por vuelo (poses crudas) |

Para regenerar todo (desde esta carpeta):
```bash
python3 -I -c "import zipfile; zipfile.ZipFile('crudos/tmp_bags.zip').extractall('crudos')"
python3 -I scripts/leer_bags.py crudos/tmp_bags datos
python3 -I scripts/graficas.py datos graficas
python3 -I scripts/animacion_barco.py datos/rosbag2_2026_11_28-02_26_53.npz 113.8 126.0 animacion/aterrizaje_barco_vuelo3 "Vuelo 3 · aterrizaje en el barco"
```

## Resultados

| Vuelo | En aire [s] | Error RMS [cm] | Error medio [cm] | Error < 20 cm [% del tiempo] | Error al contacto [cm] | Final |
|---|---|---|---|---|---|---|
| V1 (02:21) | 60 | 30 | 24 | 55 | 24 (*) | Vicon pierde al dron justo en el descenso |
| V2 (02:24) | 43 | **16** | **14** | **78** | 18 | Toca la plataforma; luego se pierden los datos |
| V3 (02:26) | 98 | 54 | 35 | 65 | **3.9** | Toca la plataforma con 4 cm de error. ~2 s después se desliza y termina en el piso, a 54 cm |
| V4 (02:32) | 108 | 39 | 33 | 30 | — | Aterriza en el piso, a 1.4 m de la plataforma |
| V5 (02:51) | 137 | 110 | 88 | 19 | — | No aterriza en la plataforma; muchos huecos de Vicon |

Oleaje de la plataforma: ±6–8 cm en vertical (amplitud de P5 a P95). Velocidad vertical P95 de ~10–14 cm/s. El movimiento es irregular, sin una frecuencia dominante, como se espera del perfil "zigzag al azar" del Arduino.

## Cómo se calcularon (para la sección de metodología)

- **Limpieza.** Vicon publica (0,0,0) cuando pierde el objeto; esas muestras se descartan.
  - También se descartan saltos de más de 5 m/s.
  - Para graficar se interpola a 50 Hz solo a través de huecos cortos: ≤ 0.5 s para el dron y ≤ 1.5 s para la plataforma.
  - La plataforma tuvo solo 46–82 % de datos válidos, por eso las gráficas tienen huecos.
- **Error horizontal.** Es la distancia en XY entre el marcador del dron y el de la plataforma.
- **Fase de seguimiento.**
  - Empieza la primera vez que el error baja de 30 cm.
  - Termina en el aterrizaje.
  - Solo cuentan los instantes con altura relativa > 40 cm.
  - El RMS, la media, el P95 y el % < 20 cm se calculan solo sobre esta fase.
- **Contacto con la plataforma.** Es el primer instante en que se cumplen las tres condiciones:
  - altura relativa ≤ 0.20 m (el marcador del dron está a ~0.19 m sobre la punta de las patas, medido con el dron en el piso);
  - error horizontal < 35 cm;
  - el dron está por encima del nivel del piso.
- (*) V1: el "contacto" se detecta justo después de un hueco de ~1.5 s en los datos del dron, con la altura relativa ya en 0.08 m. Es dudoso; conviene no citarlo como aterrizaje.

## Sobre la animación

- **Qué es real.**
  - Posición del dron relativa a la plataforma (x lateral; la vista superior muestra x e y).
  - Altura del dron.
  - Altura de la plataforma (el oleaje).
  - Cabeceo del dron.
- **Qué es decorativo.** El barco, el mar y el balanceo del barco (inclinación de ±4° calculada a partir de la velocidad del oleaje).
- **Tramo.** Vuelo 3, t = 113.8 s a 126.0 s. Es el tramo con datos continuos de la plataforma antes del contacto.
- **Velocidad.** Tiempo real; los 2.5 s antes del contacto van en cámara lenta 0.5×.
- **Final.** La animación termina ~1 s después del contacto, mientras el dron sigue sobre la cubierta. En los datos, ~1 s más tarde el dron se desliza fuera de la plataforma (ver `vuelo3_descenso.png`).
- **Formatos.** El MP4 usa el códec MPEG-4 (mp4v) porque no había H.264 disponible. Si PowerPoint no lo reproduce, usa el GIF.

## Video 3D

`animacion/aterrizaje_barco_3d_vuelo3.mp4` / `.gif` (18 s): el mismo tramo del vuelo 3 en 3D, en coordenadas del mundo.

- **Qué es real.**
  - Posición 3D del dron con su orientación completa (cuaternión Vicon).
  - Posición XY de la plataforma: el barco "navega" como se movió la plataforma.
  - Altura de la plataforma (el oleaje).
  - Yaw de la plataforma.
- **Qué es decorativo.**
  - El barco y el mar.
  - Un balanceo de ±3°.
- **Cámara.** Orbita despacio y sigue al barco.
- **Ayuda visual.** La línea punteada vertical marca el punto de la cubierta que está bajo el dron.
- **Regenerar:**
```bash
python3 -I scripts/animacion_3d.py datos/rosbag2_2026_11_28-02_26_53.npz 113.8 126.0 animacion/aterrizaje_barco_3d_vuelo3 "Vuelo 3 · aterrizaje en el barco (3D)"
```
