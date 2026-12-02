#!/bin/bash
# Pruebas de banco del F450, version 2 (secciones A2, B, C y D2/D4 de las instrucciones de Alberto).
# Se corre en la Pi. Desde la laptop, lo normal es:  bash ~/f450_para_alberto/pruebas_wifi.sh
# Solo algunas pruebas:  bash pruebas_banco.sh B2 C2 D4   (A2 se hace siempre; sin argumentos = todas)
# Es interactivo: antes de cada prueba dice que hacer y espera Enter. "s" salta una prueba.
# Solo observa: no arma, no cambia de modo, no cambia parametros (scripts de Alberto sin --volar).
# Todo queda en ~/dron_f450_sim/salidas_prueba/banco_NN/ (carpeta nueva cada vez; no sobrescribe nada).
#
# NARIZ del dron = hacia donde apunta la FLECHA IMPRESA en la Pixhawk. DERECHA = a la derecha de esa
# flecha, viendo el dron desde arriba con la flecha apuntando lejos de ti.

cd ~/dron_f450_sim || exit 1
PRUEBAS="$*"
quiere() { [ -z "$PRUEBAS" ] || [[ " $PRUEBAS " == *" $1 "* ]]; }
MAV=udpin:127.0.0.1:14552
n=1; while [ -e salidas_prueba/banco_$(printf %02d $n) ]; do n=$((n+1)); done
OUT=salidas_prueba/banco_$(printf %02d $n)
mkdir -p "$OUT/imagenes"
cp real/config_dron.json "$OUT/config_dron_usada.json"

echo "=================================================================="
echo " Pruebas de banco F450 (v2). Resultados en ~/dron_f450_sim/$OUT"
echo "------------------------------------------------------------------"
echo " VIDEO EN VIVO: abre en el navegador  http://10.42.0.1:8000"
echo "   Arriba dice si hay prueba en curso. Abajo: ID, adelante/derecha/abajo."
echo " NARIZ = flecha impresa de la Pixhawk. DERECHA = a la derecha de esa flecha."
echo " arriba_imagen en config_dron.json: $(python3 -c "import json;print(json.load(open('real/config_dron.json'))['camara']['arriba_imagen'])")"
echo " Pruebas: ${PRUEBAS:-todas}"
echo " Sin helices. El dron queda desarmado todo el tiempo."
echo "=================================================================="

# ---- voltaje (1 lectura/s) y pagina de video, toda la sesion ----
( while true; do echo "$(cut -d' ' -f1 /proc/uptime) $(vcgencmd get_throttled) $(vcgencmd pmic_read_adc EXT5V_V | grep -o '[0-9.]*V$') $(vcgencmd measure_temp)"; sync "$OUT/voltaje.txt"; sleep 1; done ) > "$OUT/voltaje.txt" 2>&1 &
VPID=$!
export VIDEO_ARCHIVO=/dev/shm/video_banco.jpg
rm -f "$VIDEO_ARCHIVO"
python3 visor_video.py --archivo "$VIDEO_ARCHIVO" > "$OUT/visor_video.log" 2>&1 &
WPID=$!
trap 'kill $VPID $WPID 2>/dev/null' EXIT

hora() { read -r -p "  Hora real (HH:MM, de tu reloj): " H; echo "$H"; }

paso() {   # paso "titulo" "instrucciones"  -> 1 si se salta
  echo
  echo "=================================================================="
  echo "$1"
  echo "------------------------------------------------------------------"
  echo -e "$2"
  echo "=================================================================="
  read -r -p "Enter para empezar, s para saltar: " R
  [ "$R" = "s" ] && { echo "  (saltada)"; echo "SALTADA" > "$OUT/$(echo "$1" | cut -d' ' -f1)_SALTADA.txt"; return 1; }
  return 0
}

guardar_imgs() { mkdir -p "$OUT/imagenes/$1"; mv logs_real/cuadro_*.png "$OUT/imagenes/$1/" 2>/dev/null; }

camara() {   # camara ARCHIVO SEGUNDOS [opciones extra]  (video en vivo; solo muestra el resumen)
  local f=$1 s=$2; shift 2
  python3 -u con_video.py real/prueba_camara.py --segundos "$s" "$@" 2>&1 | grep -v "^\[" >> "$f"
  sync
}

posicion() {   # posicion ARCHIVO "instruccion" [opciones de camara]: 6 s quieto y muestra las medianas
  local f=$1 txt=$2; shift 2
  read -r -p "  $txt  -> Enter cuando este quieto: " _
  echo "  grabando 6 s, no lo muevas..."
  VIDEO_TITULO="$(basename "$f" .txt)" camara "$f" 6 "$@"
  python3 evaluar.py pos "$f"
}

# ---------------- A2 antes ----------------
{ echo "# A2 antes   hora real: $(hora)   uptime $(cut -d' ' -f1 /proc/uptime)s"
  vcgencmd get_throttled; vcgencmd pmic_read_adc EXT5V_V; vcgencmd measure_temp
  echo "PSU max_current: $(od -An -tu4 --endian=big /proc/device-tree/chosen/power/max_current) mA"
  echo "avisos de bajo voltaje desde el arranque: $(dmesg | grep -c 'Undervoltage detected')"
} | tee "$OUT/A2_antes.txt"
read -r -p "  Con que se alimenta la Pi (marca/modelo de la fuente o BEC, y cable): " FUENTE
echo "Alimentacion: $FUENTE" | tee -a "$OUT/A2_antes.txt"

# ---------------- B2 orientacion ----------------
if quiere B2 && paso "B2 Orientacion (3 posiciones quietas, ~1 min)" "El DRON queda FIJO todo el tiempo; solo mueves el PAD, deslizandolo por el PISO (sin levantarlo).\nCamara a ~1 m del piso (mas bajo, el ID 1 se sale de la imagen al mover el pad). Tres posiciones, cada una QUIETA 6 s:\n  1) pad en el CENTRO, justo debajo de la camara (en el video, cerca de la cruz amarilla)\n  2) pad deslizado ~15 cm hacia DELANTE: hacia donde apunta la flecha de la Pixhawk\n  3) pad deslizado ~15 cm a la DERECHA de la flecha\nMide los 15 cm con la cinta. Al final dice si pasa."; then
  echo "# B2 hora real: $(hora)" > "$OUT/B2_hora.txt"
  posicion "$OUT/B2_1_centro.txt"  "1) Pad en el CENTRO"
  posicion "$OUT/B2_2_nariz.txt"   "2) Pad deslizado ~15 cm DELANTE (hacia la flecha), sin levantarlo"
  posicion "$OUT/B2_3_derecha.txt" "3) Pad deslizado ~15 cm a la DERECHA de la flecha, sin levantarlo"
  python3 evaluar.py b2 "$OUT/B2_1_centro.txt" "$OUT/B2_2_nariz.txt" "$OUT/B2_3_derecha.txt" | tee "$OUT/B2_resultado.txt"
fi

# ---------------- B3 distancias ----------------
if quiere B3 && paso "B3 Distancias (8 distancias, ~10 s cada una)" "Pad QUIETO y centrado. Mide con cinta desde la PLACA de la camara (el circuito donde esta el\nsensor, detras del lente; no la punta del lente, ni la Pixhawk, ni el marco) hasta el pad.\nLa vez pasada la vision dio ~5 cm mas que la cinta en todas las distancias. En cada distancia grabo 8 s y te digo la distancia que calcula la vision.\nEn 0.07, 0.10 y 0.15 m tambien guardo 3 imagenes (para ver si sale borrosa)."; then
  echo "# B3 hora real: $(hora)" > "$OUT/B3_hora.txt"
  for d in 0.07 0.10 0.15 0.20 0.30 0.50 0.80 1.00; do
    cm=$(python3 -c "print(int(round($d*100)))")
    read -r -p "  Placa de la camara a $d m del pad, Enter (s = saltar esta): " R
    [ "$R" = "s" ] && continue
    F="$OUT/B3_${cm}cm.txt"; echo "# B3 distancia de cinta $d m (desde la placa de la camara)" > "$F"; echo "  grabando 8 s..."
    if [ "$cm" -le 15 ]; then VIDEO_TITULO="B3 $d m" camara "$F" 8 --guardar 3; guardar_imgs "B3_${cm}cm"
    else VIDEO_TITULO="B3 $d m" camara "$F" 8; fi
    python3 evaluar.py b3 "$F" "$d" | tee -a "$OUT/B3_resumen.txt"
  done
fi

# ---------------- B4 rendimiento ----------------
if quiere B4 && paso "B4 Rendimiento (20 s)" "Pad quieto a ~0.8 m debajo de la camara."; then
  F="$OUT/B4_rendimiento.txt"; echo "# B4 hora real: $(hora)" > "$F"
  VIDEO_TITULO="B4" camara "$F" 20
  grep -A5 "RESUMEN" "$F"
fi

# ---------------- B5 exposicion ----------------
FC=n; quiere B5 && read -r -p $'\nB5 Exposicion: estas en la Flight Cage con su iluminacion? (s/n): ' FC
if [ "$FC" = "s" ] && paso "B5 Exposicion (Flight Cage)" "Pad debajo a ~0.8 m. Guardo 5 imagenes con ganancia 2 (la actual), 4 y 6.\nconfig_dron.json NO se cambia (se usan copias temporales)."; then
  F="$OUT/B5_exposicion.txt"; echo "# B5 hora real: $(hora)   en_flight_cage: s" > "$F"
  for g in 2 4 6; do
    echo "## ganancia $g" >> "$F"
    python3 -c "
import json; c=json.load(open('real/config_dron.json')); c['camara']['ganancia']=float($g)
c['camara']['calibracion']='$(pwd)/real/calib.npz'
json.dump(c,open('$OUT/config_ganancia_$g.json','w'),indent=1)"
    VIDEO_TITULO="B5 ganancia $g" camara "$F" 8 --guardar 5 --config "$OUT/config_ganancia_$g.json"
    guardar_imgs "B5_ganancia_$g"
    echo "  ganancia $g: $(grep 'Detecciones' "$F" | tail -1)"
  done
elif quiere B5; then
  echo "B5 no hecha: no estaba en la Flight Cage" > "$OUT/B5_SALTADA.txt"
fi

# ---------------- C2 inclinacion ----------------
if quiere C2 && paso "C2 Inclinacion con el Pixhawk (4 posturas quietas, ~1.5 min)" "Pixhawk conectado, SIN helices, desarmado. Pad QUIETO en el piso debajo, a ~0.5 m.\nLa camara y la Pixhawk deben ir ATORNILLADAS al dron: inclinas TODO el dron, no solo la Pixhawk.\n(La vez pasada la Pixhawk se inclino 13-23 grados pero la camara casi no: asi la prueba no sirve.)\nNo muevas el pad; inclinas el dron (unos 10-15 grados) y lo sostienes 6 s:\n  1) dron NIVELADO\n  2) dron inclinado de LADO (roll): levanta un costado\n  3) dron NIVELADO otra vez\n  4) dron inclinado hacia ADELANTE o ATRAS (pitch): levanta la cola o la nariz\nAl final dice si la compensacion de inclinacion funciona."; then
  echo "# C2 hora real: $(hora)" > "$OUT/C2_hora.txt"
  posicion "$OUT/C2_1_nivel.txt"  "1) Dron NIVELADO"                      --mav "$MAV"
  posicion "$OUT/C2_2_roll.txt"   "2) Dron inclinado de LADO (~10 grados)" --mav "$MAV"
  posicion "$OUT/C2_3_nivel.txt"  "3) Dron NIVELADO otra vez"              --mav "$MAV"
  posicion "$OUT/C2_4_pitch.txt"  "4) Dron inclinado ADELANTE/ATRAS (~10 grados)" --mav "$MAV"
  grep -h -E "GUID_OPTIONS|WP_SPD|FS_GCS|GUID_TIMEOUT|Telemetria" "$OUT/C2_1_nivel.txt" | tee "$OUT/C2_parametros.txt"
  python3 evaluar.py c2 "$OUT/C2_1_nivel.txt" "$OUT/C2_2_roll.txt" "$OUT/C2_3_nivel.txt" "$OUT/C2_4_pitch.txt" | tee "$OUT/C2_resultado.txt"
fi

# ---------------- C3 aterrizaje_real.py observando ----------------
if quiere C3 && paso "C3 aterrizaje_real.py --freq 0 (solo observa, ~45 s)" "Sin --volar: no manda nada al Pixhawk. Pad debajo de la camara.\nCuando diga 'Pad detectado', mueve el pad a mano unos 30 s. Se detiene solo a los 45 s."; then
  F="$OUT/C3_aterrizaje_observar.txt"; echo "# C3 hora real: $(hora)" > "$F"
  ls logs_real/ > "$OUT/C3_logs_antes.txt" 2>/dev/null
  VIDEO_TITULO="C3" timeout -s INT 45 python3 -u con_video.py real/aterrizaje_real.py --freq 0 --mav "$MAV" 2>&1 | grep -v "^\[" | tee -a "$F"
  ls logs_real/ > "$OUT/C3_logs_despues.txt" 2>/dev/null
  mkdir -p "$OUT/logs_real"
  for f in $(comm -13 "$OUT/C3_logs_antes.txt" "$OUT/C3_logs_despues.txt"); do cp "logs_real/$f" "$OUT/logs_real/"; done
  cp logs_real/resumen.csv "$OUT/logs_real/" 2>/dev/null
fi

# ---------------- D2 USB real ----------------
SES=$(ls -d ~/grabador_vuelo/datos/sesion_* 2>/dev/null | sort | tail -1)
D2OK=n
quiere D2 && { echo; echo "D2: la vez pasada, desconectar el USB con el Pixhawk alimentado SOLO por USB apago la Pi (LED rojo).";
  read -r -p "D2: el Pixhawk esta alimentado por su MODULO DE POTENCIA y bateria (no solo por el USB)? (s/n): " D2OK; }
[ "$D2OK" != "s" ] && quiere D2 && echo "D2 no hecha: el Pixhawk solo tenia el USB (riesgo de apagar la Pi)" > "$OUT/D2_SALTADA.txt"
if [ "$D2OK" = "s" ] && paso "D2 Desconectar el USB del Pixhawk (grabador corriendo)" "El grabador (servicio) graba en $(basename "$SES").\nSaca y mete el conector RECTO, sin torcerlo.\n  1) Desconecta el cable USB del Pixhawk.\n  2) Espera ~10 s.\n  3) Vuelve a conectarlo.\nEl grabador debe anotar 'enlace_perdido' y luego 'enlace_recuperado' solo."; then
  T0=$(python3 -c "import time;print(time.monotonic())")
  read -r -p "  Desconecta el USB, espera 10 s, reconectalo y presiona Enter: " _
  echo "  esperando la reconexion (hasta 60 s)..."
  ok=0
  for i in $(seq 1 60); do
    python3 - "$SES/eventos.csv" "$T0" <<'EOF' && { ok=1; break; }
import csv, sys
filas = [r for r in csv.DictReader(open(sys.argv[1])) if float(r["t_mono"]) > float(sys.argv[2])]
sys.exit(0 if any(r["evento"] == "enlace_recuperado" for r in filas) else 1)
EOF
    sleep 1
  done
  if [ $ok = 0 ]; then
    echo "  No se recupero en 60 s. Suele ser MAVProxy enganchado al bootloader del Pixhawk."
    read -r -p "  Reinicio MAVProxy (systemctl --user restart mavproxy)? (s/n): " RM
    if [ "$RM" = "s" ]; then
      echo "reinicio_mavproxy_manual $(date +%T)" >> "$OUT/D2_usb.txt"
      systemctl --user restart mavproxy; sleep 20
    fi
  fi
  python3 - "$SES/eventos.csv" "$T0" <<'EOF' | tee -a "$OUT/D2_usb.txt"
import csv, sys
for r in csv.DictReader(open(sys.argv[1])):
    if float(r["t_mono"]) > float(sys.argv[2]) and r["evento"] not in ("tasas",):
        print(f"  {r['t_mono']:>12s}  {r['evento']:18s} {r['detalle'][:90]}")
EOF
  grep -q enlace_recuperado "$OUT/D2_usb.txt" && echo "  D2: PASA (se reconecto solo)" | tee -a "$OUT/D2_usb.txt" \
    || echo "  D2: FALLA (no aparece enlace_recuperado)" | tee -a "$OUT/D2_usb.txt"
fi

# ---------------- D4 radio ----------------
SES=$(ls -d ~/grabador_vuelo/datos/sesion_* 2>/dev/null | sort | tail -1)
if quiere D4 && paso "D4 Radio (dron desarmado)" "Enciende el radio (el receptor debe enlazar). Cuando presiones Enter, mueve los 4 sticks\nde extremo a extremo y el switch de modos durante 10 s. NO armes."; then
  T0=$(python3 -c "import time;print(time.monotonic())")
  echo "  mueve los sticks 10 s..."; sleep 10
  python3 - "$SES/RC_CHANNELS.csv" "$T0" <<'EOF' | tee "$OUT/D4_radio.txt"
import csv, sys
filas = [r for r in csv.DictReader(open(sys.argv[1])) if float(r["t_mono"]) > float(sys.argv[2])]
if not filas:
    print("  D4: sin filas de RC_CHANNELS en esos 10 s (el grabador corre?)"); sys.exit()
print(f"  filas: {len(filas)}   chancount: {sorted(set(r['chancount'] for r in filas))}   rssi: {sorted(set(r['rssi'] for r in filas))[:3]}")
movio = 0
for c in range(1, 9):
    v = [int(r[f"chan{c}_raw"]) for r in filas]
    movio += (max(v) - min(v)) > 200
    print(f"  chan{c}: min {min(v):5d}  max {max(v):5d}")
print("  D4: PASA (los canales cambian)" if movio >= 4 else "  D4: FALLA (los canales no cambian: radio apagado o receptor sin enlazar)")
EOF
fi

# ---------------- A2 despues ----------------
{ echo "# A2 despues   hora real: $(hora)   uptime $(cut -d' ' -f1 /proc/uptime)s"
  vcgencmd get_throttled; vcgencmd pmic_read_adc EXT5V_V; vcgencmd measure_temp
  echo "avisos de bajo voltaje desde el arranque: $(dmesg | grep -c 'Undervoltage detected')"
  dmesg | grep -E 'Undervoltage|normalised' | tail -6
} | tee "$OUT/A2_despues.txt"
[ -n "$SES" ] && cp "$SES/eventos.csv" "$OUT/grabador_eventos_$(basename "$SES").csv"
sync
echo
echo "LISTO. Todo quedo en ~/dron_f450_sim/$OUT"
