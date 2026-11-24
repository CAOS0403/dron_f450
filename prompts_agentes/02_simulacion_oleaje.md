# Prompt para agente: simular oleaje realista en la plataforma (Gazebo + simulación offline)

> Copia todo lo de abajo como mensaje inicial del agente. Directorio de trabajo: `~/dron_450/dron_f450` (repo git `CAOS0403/dron_f450`, rama `main`).

---

## Contexto

Aterrizamos un dron F450 sobre una plataforma que oscila en Z usando un pad ArUco. Hasta ahora la plataforma se simula como una senoide (0.126 Hz, ±6 cm, igual que la del laboratorio). El profesor señaló que en un caso real, como una lancha, el movimiento **no es periódico**, y que el control debe probarse contra un oleaje realista. Otro agente está cambiando el controlador para que actúe en tiempo real (`prompts_agentes/01_controlador_tiempo_real.md`). Tu trabajo es darle **un movimiento de plataforma realista y reproducible** contra el cual probarlo.

Dónde se simula hoy la plataforma:
- **Gazebo Harmonic + SITL:** `simulacion/` (integrada desde la rama de Alberto; lee primero `simulacion/CLAUDE.md` y `simulacion/README.md`). La copia vieja en `f450_para_alberto/dron_f450_sim/` no se usa.
  - Modelo `models/oscillating_platform/model.sdf`: junta prismática `lift` en Z (límites ±0.25 m en el SDF; el README dice ±0.15 m, verifica cuál vale).
  - Mundo `worlds/plataforma_oscilatoria.sdf`.
  - `scripts/oscilar_plataforma.py` publica la consigna en `/plataforma/cmd_z` con el **reloj de simulación**. Ya tiene los perfiles `seno`, `suma`, `cambio`, `barrido` y `aleatorio`, más una rampa de entrada.
  - Lee `README.md` de ese paquete (secciones 2, 7, 8 y 9).
- **Simulación offline sin Gazebo:** `simulacion/tools/prueba_offline.py` (cámara sintética y modelo del vehículo).
- **Simulador rápido de la lógica de `aterrizar.py`:** `codigo_pi/sim_aterrizaje.py`, con `pad_z(tt)` = senoide aplanada; opciones `--amp-z` y `--osc`.
- Datos reales de la plataforma del laboratorio, por si quieres calibrar o reproducir: columna `plat_U` en `vuelos_20261123_sesion116_119/dron_real/logs_real/aterrizaje_*.csv` (~0.12–0.14 Hz, ±6–13 cm; incluye la deriva de la altura del dron).

## Tarea

1. **Generador de oleaje común** (un solo módulo, por ejemplo `simulacion/scripts/oleaje.py`, sin dependencias aparte de numpy) que dé `z(t)`, `vz(t)` y `az(t)` de la plataforma (heave):
   - Un espectro **JONSWAP** (o Pierson-Moskowitz) con parámetros `Hs` (altura significativa), `Tp` (periodo pico) y `gamma`, sumando 50–200 componentes con fases aleatorias (`--semilla`) y frecuencias con jitter, para que no se repita.
   - **Escalado al laboratorio:** hay que reducir la escala del oleaje real (Froude) para que quepa en la carrera de la junta y para que las velocidades y aceleraciones queden dentro de lo que el dron puede seguir (retraso ~0.3 s y constante ~0.8 s). Define presets con nombre, por ejemplo `calma`, `moderado` y `fuerte`, y ajusta `Hs` y `Tp` escalados. Documenta su |vz| p95 y su |az| p95.
   - Opcionales y parametrizables: **grupos de olas** (envolvente que varía la amplitud), **ráfagas o "olas raras"** esporádicas y una deriva lenta de `Tp`, para que no exista una frecuencia única.
   - Saturación suave dentro de la carrera de la junta, con aviso si se recorta.
   - Opción de grabar y reproducir la serie (CSV `t,z,vz,az`) para que todas las corridas de una comparación usen exactamente el mismo mar.
2. **Integración:**
   - `oscilar_plataforma.py --perfil oleaje --preset moderado --semilla N` (y `--perfil archivo --csv serie.csv`). Mantén la rampa de entrada y el uso del reloj de simulación.
   - `prueba_offline.py` y `codigo_pi/sim_aterrizaje.py`: una opción para usar el mismo generador en lugar de la senoide.
   - Opcional: si es viable, agrega roll y pitch de la plataforma (otra junta en el SDF), porque en una lancha el pad también se inclina. Si lo haces, que sea opcional y que no rompa el mundo actual.
3. **Herramienta de verificación** (`tools/ver_oleaje.py`): grafica `z`, `vz` y `az`, el espectro (FFT) y un histograma, y muestra estadísticas (Hs medido, Tp, p95 de |vz| y |az|). La gráfica debe mostrar claramente que **no hay un único periodo** y que el estimador de fase actual (`EstimadorFase` de `aterrizaje_pd_ff.py`) no logra fijar un periodo estable, o lo fija y luego se equivoca.
4. **Campaña de comparación:** deja un script (por ejemplo `tools/campana_oleaje.sh`) que corra N intentos por preset y por modo de control (`--sync-modo fase` contra el modo de tiempo real del otro agente, cuando exista) y junte `resumen.csv` para `tools/comparar_resumen.py`.

## Restricciones
- No edites los archivos de `dron_real_prueba/` que están en `dron_real_prueba/pi/VERSION.txt` (deben conservar su sha256).
- No toques el controlador (`aterrizaje_pd_ff.py`); eso es del otro agente. Solo agrega la manera de mover la plataforma.
- Gazebo corre a ~30–60 % del tiempo real en la VM: todo con el reloj de simulación.
- OpenCV en la laptop solo está en `~/venv_sitl`. No hagas push sin que el usuario lo pida.

## Entrega
- Los archivos nuevos y modificados, la sección "Oleaje realista" en el README del paquete (cómo correr cada preset y qué representa físicamente, con su escala) y una figura por preset en `simulacion/resultados_offline/oleaje/`.
- Un resumen corto en español: los presets elegidos con sus estadísticas y una corrida de ejemplo del controlador actual con `--preset moderado` (tasa de éxito y espera de sincronía), como línea base.
