# Prompt para agente: Arduino de la plataforma con movimiento de oleaje (no periódico)

> Copia todo lo de abajo como mensaje inicial del agente. Directorio de trabajo: `~/dron_450/dron_f450` (repo git `CAOS0403/dron_f450`, rama `main`). El código del Arduino ya está en el repo: `plataforma_arduino/` (lee su `LEEME.md`). El que corre en la plataforma es `plataforma_oleaje_zigzag_max/` (stepper + A4988 + banda GT2 en mesa de tijera, más 4 motores TT en zig-zag con 2 L298N); los anteriores están en `original/`.

---

## Contexto

Aterrizamos un dron F450 sobre una plataforma que sube y baja (solo en Z), movida por un Arduino. Hoy el Arduino genera un movimiento **periódico**: lo medido con la cámara del dron es ~0.126 Hz (periodo 7.9 s), ±6 cm (15–19 cm pico a pico), con la forma algo aplanada en los extremos (notas: `notas_claude/plataforma-oscilante-z.md`; datos en la columna `plat_U` de `vuelos_20261123_sesion116_119/dron_real/logs_real/aterrizaje_*.csv`).

El profesor señaló que en un caso real (por ejemplo, una lancha) el oleaje no es periódico, así que el control del dron debe actuar en tiempo real, sin predecir la frecuencia. Ya se está trabajando en:
- el controlador en tiempo real (`prompts_agentes/01_controlador_tiempo_real.md`);
- un generador de oleaje para la simulación (`prompts_agentes/02_simulacion_oleaje.md`): un módulo `simulacion/scripts/oleaje.py` con espectro JONSWAP escalado, presets `calma` / `moderado` / `fuerte`, semilla y la posibilidad de grabar y reproducir la serie `t,z,vz,az` en CSV. Si todavía no existe, coordina su formato con ese prompt y no dupliques la física.

**Tu tarea:** que la plataforma REAL reproduzca ese mismo tipo de oleaje (y, de ser posible, exactamente las mismas series que la simulación), de forma segura y medible.

## Paso 0: entender el hardware (no adivines)
Lee los sketches de `plataforma_arduino/` (ya dicen placa, pines, micropasos, banda GT2, carrera ~77 mm de banda y los motores TT del zig-zag) y anota en `plataforma_arduino/HARDWARE.md`:
- qué placa es (Uno, Nano, Mega, ESP32…): limita la RAM y el flash disponibles;
- el actuador (motor a pasos con driver, servo, DC con encoder, actuador lineal…), el mecanismo (husillo, leva, manivela, polea) y cómo se convierte un paso o un PWM en milímetros;
- la carrera útil, los finales de carrera o el homing, la velocidad y aceleración máximas que soporta sin perder pasos ni calentarse, y la masa que mueve;
- cómo se programa hoy la frecuencia y la amplitud (constantes, potenciómetro, serial).

Si algo no se deduce del código, **pregúntale al usuario** antes de mover el hardware: carrera, tipo de motor y si hay finales de carrera.

## Lo que hay que implementar (`plataforma_arduino/plataforma_oleaje/plataforma_oleaje.ino`)
1. **Modos seleccionables por serial** (115200 baudios, comandos de texto simples, y un modo por defecto al encender que sea seguro: quieta en el centro):
   - `SENO f A`: el movimiento actual (para repetir los vuelos ya hechos y poder comparar);
   - `OLEAJE preset semilla`: suma de 8–16 senos con frecuencias, amplitudes y fases tomadas del espectro (tabla en PROGMEM generada desde Python) y una envolvente lenta (grupos de olas). Sin un periodo dominante fijo;
   - `SERIE n`: reproduce una serie pregrabada `z(t)` muestreada a 20–50 Hz, guardada en PROGMEM, con interpolación lineal. Así el mar de una prueba real puede ser **exactamente** el mismo que el de una corrida en Gazebo;
   - `PARAR`: rampa suave al centro y quieta. `ESTADO`: modo actual, posición y tiempo.
2. **Generador de las tablas desde Python** (`plataforma_arduino/generar_tablas.py`): con `simulacion/scripts/oleaje.py`, escribe `tablas_oleaje.h` (presets en milímetros, ya escalados a la carrera real y con los límites de velocidad y aceleración aplicados) y las series para `SERIE n`. Verifica que entren en la memoria de la placa e imprime los bytes usados.
3. **Seguridad del movimiento:**
   - rampa de entrada y de salida (2–3 s);
   - saturación de posición dentro de la carrera, con margen;
   - limitación de **velocidad y aceleración** antes de mandar al actuador (perfil con jerk acotado si el actuador es de pasos);
   - homing al encender si hay finales de carrera;
   - paro inmediato con `PARAR` o con un botón físico si existe;
   - si se pierde el serial no pasa nada: el movimiento sigue o para, según una opción documentada.
4. **Medir la verdad del terreno** (lo más importante para el análisis): la plataforma debe **reportar su posición** a 50 Hz por serial (`t_ms, z_cmd_mm, z_real_mm` si hay encoder, o los pasos contados), para tener la verdad de lo que hizo durante cada vuelo. Agrega un script para la laptop o la Pi (`plataforma_arduino/registrar_plataforma.py`, pyserial) que lo guarde en CSV con el reloj de la máquina. Propón cómo sincronizarlo con los logs del dron. Por ejemplo, un LED en el pad que parpadee con un código al iniciar la serie y que la cámara pueda ver, o marcar el inicio con un comando por serial desde la Pi y registrar el `tb_ms` de la Pixhawk en ese instante. Recuerda que la Pi no tiene NTP ni RTC.
5. **Compatibilidad:** el comportamiento actual (seno a 0.126 Hz, ±6 cm) debe poder reproducirse con un solo comando, para comparar contra los vuelos ya hechos.

## Validación (sin el dron)
- Banco: corre cada modo ≥ 2 min y registra con `registrar_plataforma.py`. Compara `z_cmd` contra `z_real` (o contra la posición medida con la cámara de la Pi apuntando al pad, con `dron_real.sh seco`). Reporta el retraso, el error RMS, y si el actuador pierde pasos o se satura.
- Grafica (`plataforma_arduino/ver_registro.py`) `z`, `vz` y el espectro: con `OLEAJE` no debe haber un pico único dominante, y con `SENO` debe salir 0.126 Hz.
- Comprueba que |vz| y |az| máximos queden dentro de lo que el dron puede seguir (dron: ~0.3 s de retraso y ~0.8 s de constante vertical; apunta a |vz| p95 ≤ 0.15–0.25 m/s para el preset `moderado`) y dentro de los límites del actuador.

## Restricciones
- No subas nada al Arduino ni muevas la plataforma sin confirmación del usuario. Avisa antes de la primera prueba en banco y pide que alguien esté junto a la plataforma con el paro a la mano.
- No modifiques `plataforma_arduino/original/` ni `plataforma_oleaje_zigzag_max/`: haz el sketch nuevo en otra carpeta y conserva el zig-zag XY de los motores TT.
- Toolchain: `arduino-cli` (indica la placa y el puerto; en WSL el puerto USB puede requerir `usbipd`). Si no está instalado, dile al usuario cómo instalarlo.
- Escribe en español. No hagas push sin que el usuario lo pida.

## Entrega
- `plataforma_arduino/` con: el sketch nuevo, `generar_tablas.py`, `tablas_oleaje.h`, `registrar_plataforma.py`, `ver_registro.py`, `HARDWARE.md` y un `LEEME.md` (cómo cargarlo, los comandos por serial, los presets con su escala física y cómo registrar la verdad del terreno durante un vuelo).
- Un resumen corto con los resultados del banco (tabla por modo: amplitud, |vz| p95, |az| p95, error de seguimiento) y los pasos que faltan para volar el dron con `OLEAJE`.
