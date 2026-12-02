Soy Carlos. Necesito calibrar los ESC (los 4 motores) de mi dron F450. Trabaja en español.

## Contexto del dron

- **Equipo:** F450 con Pixhawk 1 (ArduCopter 4.7.1), 4 ESC de 20 A, motores 920KV y LiPo 3S de 2200 mAh. Lleva una Raspberry Pi 5 a bordo.
- **Por qué calibrar:** los motores no empujan parejo.
  - Estando desarmado, los motores de las salidas 1 y 3 se movían o daban tirones solos.
  - Al despegar, el dron se va de lado o se voltea.
  - Sospecha: los ESC nunca se calibraron juntos y cada uno entiende distinto el rango de PWM.
- **Rango de PWM** [leído del Pixhawk]: `MOT_PWM_MIN = 1017` y `MOT_PWM_MAX = 2021`. `MOT_SPIN_ARM = 0.10`, `MOT_SPIN_MIN = 0.15`.
- **Marco:** `FRAME_CLASS 1`, `FRAME_TYPE 18` (BetaFlight X Reversed). La nariz son los brazos rojos (flecha de la Pixhawk).
- **Salidas** (`SERVO1..4_FUNCTION = 36/33/35/34`):

  | Salida | Motor | Brazo | Posición | Giro |
  |---|---|---|---|---|
  | 1 | 4 | rojo cerca del cable amarillo | adelante-izquierda | ↺ |
  | 2 | 1 | blanco lejos | atrás-derecha | ↺ |
  | 3 | 3 | blanco cerca | atrás-izquierda | ↻ |
  | 4 | 2 | rojo lejos | adelante-derecha | ↻ |

- **Energía:**
  - La Pixhawk se alimenta de la LiPo por su módulo de potencia.
  - La Pi se alimenta de la **misma LiPo** por un buck (5.1–5.2 V). **Si se desconecta la LiPo, la Pi también se apaga.**
  - `BATT_MONITOR = 4`: el voltaje se lee en `SYS_STATUS.voltage_battery`.
- **Botón de seguridad:** `BRD_SAFETY_DEFLT = 1`. El botón se activa en cada arranque y Carlos tiene que presionarlo.
- **Armar y desarmar:** perilla VrB del radio (canal 6, `RC6_OPTION = 153`). A la derecha arma, a la izquierda desarma.

## Cómo conectarte

- **Pi:** `ssh pi` (cable, 192.168.137.242) o `ssh pi-wifi` (Wi-Fi `dron-pi`, 10.42.0.1). Usuario `drones`, con llave; no pide contraseña.
- **sudo:** pide contraseña. **Pídesela a Carlos** si la necesitas. No la guardes en ningún lado.
- **Pixhawk:** conectada por **UART** (TELEM2 → `/dev/ttyAMA0`, 921600). MAVProxy corre como servicio de usuario (`systemctl --user status mavproxy`) y reenvía a varios puertos UDP.
  - **Para tus scripts usa `udpin:127.0.0.1:14552`** (pymavlink ya está instalado en la Pi).
  - La 14551 es de otros scripts; la 14553, del servicio `grabador_vuelo`.
- **El USB de la Pixhawk NO se usa.** Conectarlo o desconectarlo con todo encendido apagó la Pi varias veces.
- **Grabador:** registra todo a 50 Hz en `~/grabador_vuelo/datos/sesion_NNN/` (`SERVO_OUTPUT_RAW.csv`, `RC_CHANNELS.csv`, `eventos.csv`, etc.). Sirve para verificar.
- **Video con telemetría:** `python3 ~/dron_f450_sim/tele_vivo.py --puerto 8001` → http://10.42.0.1:8001 (muestra los 4 motores y la batería).
- **Antecedentes:** la memoria del proyecto en `~/.claude/projects/-home-zzz/memory/drone-landing-pi-setup.md`, y el resumen del 9-nov en `~/f450_para_alberto/entrega2/alberto/CAMBIOS_F450_20261109.md`.

## Reglas de seguridad (obligatorias)

1. **SIN HÉLICES** en toda la calibración. Pregúntale a Carlos y espera a que confirme que quitó las 4 antes de cualquier cosa que haga girar motores.
2. **No cambies ningún parámetro sin el OK explícito de Carlos.** Antes de cambiarlo, guarda el valor anterior en un JSON en la Pi.
3. No armes desde scripts salvo que Carlos lo pida en ese momento. **Nunca** uses el armado forzado (21196), salvo para desarmar en una emergencia.
4. LiPo cargada: más de 11.4 V en reposo. Si baja de 10.5 V, para y avisa.
5. Explica cada paso **antes** de pedirle a Carlos que conecte o desconecte la batería, porque la Pi se apaga con eso.

## Qué hacer

**1. Diagnóstico antes.** Con la LiPo conectada, sin hélices y desarmado:
- Revisa voltaje, `get_throttled` de la Pi y estado de la Pixhawk.
- Haz una **prueba de motores** (`MAV_CMD_DO_MOTOR_TEST`, orden en secuencia, 5 % durante 3 s cada uno, con 5 s de pausa) y pregúntale a Carlos si los 4 arrancan igual.
- Busca en el grabador si con el dron desarmado las salidas se quedan en 1017.

**2. Calibración de los 4 ESC a la vez** (procedimiento semiautomático de ArduPilot). Con el OK de Carlos:
1. Respalda y pon `ESC_CALIBRATION = 3`.
2. Pídele a Carlos que **desconecte la LiPo** (la Pi se apaga) y que la **vuelva a conectar**.
3. Al arrancar, la Pixhawk entra en modo de calibración. Si el botón de seguridad lo pide, **Carlos lo presiona**.
4. La Pixhawk manda **máximo (2021) y luego mínimo (1017)** a los ESC, y estos **pitan** para confirmar cada uno.
5. Carlos **desconecta y vuelve a conectar la LiPo**. `ESC_CALIBRATION` debe volver solo a 0; comprúebalo al reconectarte a la Pi.

Si el semiautomático no funciona, guía a Carlos en la **calibración "todos a la vez" con el radio**:
1. Acelerador **arriba** y conectar la LiPo.
2. Esperar al patrón de LEDs y desconectar.
3. Reconectar con el acelerador todavía arriba.
4. Presionar el botón de seguridad; los ESC pitan.
5. Acelerador **abajo**; los ESC pitan otra vez.

La calibración del radio en el Pixhawk está así: acelerador `RC3_MIN 1100`, `RC3_MAX 2000`. Revísala antes. El radio es un FlySky FS-i6 y su mínimo del acelerador cambia (1003–1100).

Consulta la documentación oficial de ArduPilot sobre calibración de ESC si tienes dudas.

**3. Verificación después:**
- Repite la prueba de motores al 5 % y al 10 %: los 4 deben arrancar al mismo tiempo y sonar parejo.
- Revisa que desarmado ya **no** se muevan solos los motores 1 y 3.
- Opcional, con Carlos: armar con la perilla, acelerador ~30 % sin hélices 5 s, y comparar en el grabador que las 4 salidas sean parecidas con el dron nivelado.

**4. Al final:** dime qué parámetros cambiaste (antes → después), qué observó Carlos en cada paso y si quedó resuelto. Agrégalo a `~/f450_para_alberto/entrega2/alberto/CAMBIOS_F450_20261109.md` en una sección nueva con fecha.
