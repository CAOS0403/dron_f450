// Plataforma: oleaje vertical (stepper + A4988, polea GT2) + desplazamiento XY en zig-zag (4 motores TT, 2 puentes H)
// La parte de la polea es la misma que oleaje_arduino_v2 (mismos pines y misma onda senoidal).
//
// VERSION "BARRIDO" (23 nov 2026): igual que la "max", pero la FRECUENCIA de la polea VARIA en un barrido
// fijo (no al azar): 0.20 -> 0.25 -> ... -> 0.50 -> 0.45 -> ... -> 0.25 Hz y se repite (12 ciclos, ~37 s).
// Cada ciclo completo de la onda usa una frecuencia; el cambio se hace en el extremo de arranque (pos. 0),
// donde la mesa esta quieta, asi que no hay saltos de posicion ni de velocidad. Misma carrera (~77 mm).
// Por serial (115200) se imprime cada cambio: "ciclo N  f=0.35 Hz  T=2.857 s  t=123456 ms".
// Para 0.50 Hz el tope de pulsos se subio de 5000 a ~5560 pasos/s (INTERVALO_MIN_US 200 -> 180), asi el
// pico pedido sigue en ~87 % del tope (en la "max" era 90 %).
// Si pierde pasos: bajar el ultimo valor de FRECUENCIAS_HZ (p. ej. quitar 0.50) o subir INTERVALO_MIN_US.
//
// Notas heredadas de la VERSION "MAX" (23 nov 2026), cambios respecto a plataforma_oleaje_zigzag (original en ../original/):
//  - Motores TT: PWM 255 (100 %) en TODO, recta y giro (antes la recta iba a 230). Se conserva la
//    rampa de 300 ms al arrancar cada tramo para no meter el pico de corriente de golpe.
//  - Polea: oscila a la maxima velocidad que permite el tren de pulsos. Antes el tope era 2500 pasos/s
//    con 16 micropasos = 47 rpm del motor -> periodo 7.7 s (0.13 Hz, lo medido en vuelo: 0.126 Hz).
//    Ahora 8 micropasos y 5000 pasos/s de tope (188 rpm, holgado para un NEMA 17): periodo ~2.1 s
//    (~0.47 Hz) con la misma carrera (~77 mm de banda).
//  - La onda se recalcula una vez por milisegundo (antes un cos() en cada vuelta del loop, ~0.1 ms en
//    un AVR, que no dejaba dar pasos tan seguidos) y DIR solo se escribe cuando cambia de sentido.
//  - FRACCION_VEL_MAX 0.90: la onda pide como pico el 90 % del tope de pulsos. Con 1.0 el pico pedido
//    es exactamente el tope y el motor se queda atras en el centro de la carrera (la onda sale aplanada
//    y con retraso), asi que 0.90 es la maxima oscilacion que se sigue limpia.
//  Si el motor zumba, vibra o PIERDE PASOS (la mesa ya no regresa al mismo extremo: el cero se corre y
//  puede llegar al tope), subir INTERVALO_MIN_US (250 -> ~0.37 Hz; 400 con 16 micropasos = lo de antes).
// La posicion 0 de la polea es un EXTREMO del recorrido: coloque la mesa en ese extremo antes de energizar.
//
// Puente H IZQUIERDO -> motores TT del lado izquierdo   (canal A = delantero, canal B = trasero)
// Puente H DERECHO   -> motores TT del lado derecho     (canal A = delantero, canal B = trasero)
// Giro tipo tanque: un lado avanza y el otro se detiene (giro suave) o va en reversa (giro en su eje).

// ======================= POLEA =======================
const uint8_t PIN_STEP = 5;
const uint8_t PIN_DIR  = 3;
const uint8_t PIN_EN   = 8;
const uint8_t PIN_MS1  = 9;   // M0
const uint8_t PIN_MS2  = 10;  // M1
const uint8_t PIN_MS3  = 11;  // M2

// ======================= PUENTES H (nuevos) =======================
// Velocidad comun de los 4 motores: unico pin PWM libre (6) -> a ENA y ENB de AMBOS puentes
// (quitar los jumpers de ENA/ENB en los L298N).
const uint8_t PIN_PWM_TT = 6;

// Puente H izquierdo
const uint8_t IZQ_IN1 = 2;   // canal A (motor izq. delantero)
const uint8_t IZQ_IN2 = 4;
const uint8_t IZQ_IN3 = 7;   // canal B (motor izq. trasero)
const uint8_t IZQ_IN4 = 12;

// Puente H derecho
const uint8_t DER_IN1 = A0;  // canal A (motor der. delantero)
const uint8_t DER_IN2 = A1;
const uint8_t DER_IN3 = A2;  // canal B (motor der. trasero)
const uint8_t DER_IN4 = A3;

// ======================= Mecanica de la polea (AJUSTAR) =======================
const float PASOS_VUELTA_MOTOR = 200.0;  // Motor de 1.8 grados
const int   MICROPASOS         = 8;      // 1, 2, 4, 8 o 16 (antes 16: con 8 cada pulso mueve el doble)
const int   DIENTES_POLEA      = 20;     // Dientes de la polea del motor
const float PASO_BANDA_MM      = 2.0;    // GT2 = 2 mm
const float CARRERA_MM         = 230.0 / 3.0;  // Recorrido usado: un tercio de 230 mm (~77 mm)
const bool  INVERTIR_SENTIDO   = true;   // Cambiar si el primer movimiento va hacia el tope

// --- Oleaje: barrido de frecuencias (una por ciclo completo, en este orden, y se repite) ---
const float FRECUENCIAS_HZ[] = {0.20, 0.25, 0.30, 0.35, 0.40, 0.45, 0.50, 0.45, 0.40, 0.35, 0.30, 0.25};
const uint8_t N_FRECUENCIAS = sizeof(FRECUENCIAS_HZ) / sizeof(FRECUENCIAS_HZ[0]);

// --- Limites del stepper ---
const unsigned long INTERVALO_MIN_US = 180;  // Max. ~5560 pasos/s (max: 200; original: 400)
const unsigned int  ANCHO_PULSO_US   = 5;

// ======================= Zig-zag (AJUSTAR en pruebas) =======================
const uint8_t PWM_RECTO          = 255;   // 100 %: avanzar recto (antes 230)
const uint8_t PWM_GIRO           = 255;   // 100 %: giro en su eje
const unsigned long T_RAMPA_MS   = 300;   // rampa 0 -> PWM al arrancar cada movimiento
const unsigned long T_RECTO_MS  = 2000;   // Recta en el sentido del antiguo "regreso" (reversa)
const unsigned long T_GIRO_MS   = 3000;   // Giro en su eje, SIEMPRE al mismo lado (el del primer giro anterior)
const unsigned long T_PAUSA_MS  = 200;   // Paro breve entre cambios (evita picos de corriente)
const bool GIRO_EN_SU_EJE       = true;  // false: el otro lado se detiene | true: el otro lado va en reversa
const unsigned long T_ESPERA_INICIO_MS = 10000;  // Espera al encender antes de mover polea y carro
const uint8_t PIN_LED = 13;      // LED integrado: parpadea durante la espera
// Si un lado gira al reves por cableado, cambiar aqui en vez de mover cables:
const bool INVERTIR_IZQ = false;
const bool INVERTIR_DER = false;

// ======================= Calculos derivados (polea) =======================
const float MM_POR_VUELTA   = DIENTES_POLEA * PASO_BANDA_MM;
const float PASOS_POR_MM    = PASOS_VUELTA_MOTOR * MICROPASOS / MM_POR_VUELTA;
const float AMPLITUD_PASOS  = (CARRERA_MM / 2.0) * PASOS_POR_MM;  // Mitad del recorrido
const float VEL_MAX_PASOS_S = 1000000.0 / INTERVALO_MIN_US;
// Para x(t) = A(1 - cos(w t)), la velocidad pico es A*w = A*2*pi*f

float frecuenciaMaxima() {
  float fm = 0;
  for (uint8_t i = 0; i < N_FRECUENCIAS; i++) if (FRECUENCIAS_HZ[i] > fm) fm = FRECUENCIAS_HZ[i];
  return fm;
}

long posActual = 0;              // 0 = extremo de arranque
long objetivoPolea = 0;          // posicion pedida por la onda (se recalcula 1 vez por ms)
unsigned long msObjetivo = 0xFFFFFFFF;
int8_t dirActual = 0;            // ultimo sentido escrito en DIR (0 = ninguno aun)
unsigned long ultimoPaso = 0;
unsigned long tCiclo = 0;        // inicio del ciclo actual de la onda (en la pos. 0)
uint8_t idxFrec = 0;             // frecuencia actual dentro de FRECUENCIAS_HZ
unsigned long periodoMs = 0;     // periodo del ciclo actual
unsigned long nCiclo = 0;        // ciclos completados

void iniciarCiclo(unsigned long t) {
  tCiclo = t;
  periodoMs = (unsigned long)(1000.0 / FRECUENCIAS_HZ[idxFrec] + 0.5);
  nCiclo++;
  // Cabe en el buffer de salida del Serial (no bloquea al stepper); se imprime con la mesa quieta
  Serial.print("ciclo "); Serial.print(nCiclo);
  Serial.print("  f="); Serial.print(FRECUENCIAS_HZ[idxFrec], 2);
  Serial.print(" Hz  T="); Serial.print(periodoMs / 1000.0, 3);
  Serial.print(" s  t="); Serial.print(t); Serial.println(" ms");
}

// ======================= Estado del movimiento =======================
// Ciclo infinito: RECTA (reversa, T_RECTO_MS) -> pausa -> GIRO (mismo lado siempre, T_GIRO_MS) -> pausa -> ...
const int N_TRAMOS = 2;
int  indice = 0;           // 0 = recta, 1 = giro
bool enPausa = false;
unsigned long inicioEstado = 0;

// ---------- Rampa de PWM (no bloquea al stepper) ----------
// Cada movimiento arranca en 0 y sube a su PWM en T_RAMPA_MS para evitar el pico de corriente.
uint8_t pwmObjetivo = 0;
uint8_t pwmActual = 0;
unsigned long inicioRampa = 0;

void iniciarRampa(uint8_t objetivo) {
  pwmObjetivo = objetivo;
  inicioRampa = millis();
  pwmActual = 0;
  analogWrite(PIN_PWM_TT, 0);
}

void actualizarRampa() {
  unsigned long t = millis() - inicioRampa;
  uint8_t v = (t >= T_RAMPA_MS) ? pwmObjetivo
                                : (uint8_t)((uint32_t)pwmObjetivo * t / T_RAMPA_MS);
  if (v != pwmActual) {          // solo escribe cuando cambia
    analogWrite(PIN_PWM_TT, v);
    pwmActual = v;
  }
}

// ---------- Motores TT ----------
// dir: 1 adelante, -1 atras, 0 libre (paro)
void canal(uint8_t inA, uint8_t inB, int dir) {
  digitalWrite(inA, dir > 0 ? HIGH : LOW);
  digitalWrite(inB, dir < 0 ? HIGH : LOW);
}

void lado(bool izquierdo, int dir) {
  if (izquierdo) {
    if (INVERTIR_IZQ) dir = -dir;
    canal(IZQ_IN1, IZQ_IN2, dir);
    canal(IZQ_IN3, IZQ_IN4, -dir);  // canal B cableado al reves
  } else {
    if (INVERTIR_DER) dir = -dir;
    canal(DER_IN1, DER_IN2, dir);
    canal(DER_IN3, DER_IN4, -dir);  // canal B cableado al reves
  }
}

void mover(int dirIzq, int dirDer) {
  lado(true, dirIzq);
  lado(false, dirDer);
}

bool esGiro(int i) { return i == 1; }

void iniciarTramo() {
  enPausa = false;
  inicioEstado = millis();
  if (!esGiro(indice)) {
    mover(-1, -1);               // recta en el sentido del antiguo regreso (reversa)
    iniciarRampa(PWM_RECTO);
  } else {
    int otro = GIRO_EN_SU_EJE ? -1 : 0;
    mover(1, otro);              // giro en su eje, siempre igual (como el primer giro del zig-zag anterior)
    iniciarRampa(PWM_GIRO);
  }
}

void iniciarPausa() {
  enPausa = true;
  inicioEstado = millis();
  mover(0, 0);
  iniciarRampa(0);   // PWM a 0 en las pausas
}

unsigned long duracionTramo(int i) {
  return esGiro(i) ? T_GIRO_MS : T_RECTO_MS;
}

void actualizarZigZag() {
  unsigned long t = millis() - inicioEstado;
  if (enPausa) {
    if (t >= T_PAUSA_MS) iniciarTramo();
  } else if (t >= duracionTramo(indice)) {
    indice = (indice + 1) % N_TRAMOS;   // recta -> giro -> recta -> ...
    iniciarPausa();
  }
}

// ---------- Polea (misma logica que antes, sin bloquear) ----------
void actualizarPolea() {
  // Fase normalizada (0 a 1) calculada con enteros para evitar perdida de precision en marchas largas
  // La onda depende de millis(): solo cambia una vez por ms, asi que el cos() se calcula una vez por ms
  // Cada ciclo arranca y termina en la pos. 0 (velocidad 0): ahi se cambia de frecuencia sin saltos.
  unsigned long ms = millis();
  if (ms != msObjetivo) {
    msObjetivo = ms;
    while (ms - tCiclo >= periodoMs) {                       // termino el ciclo: siguiente frecuencia
      idxFrec = (idxFrec + 1) % N_FRECUENCIAS;
      iniciarCiclo(tCiclo + periodoMs);                      // sin acumular retraso
    }
    float fase = (ms - tCiclo) / (float)periodoMs;           // 0 a 1 dentro del ciclo
    float ola = -cos(TWO_PI * fase);                         // Rango: -1 a 1
    objetivoPolea = lround(AMPLITUD_PASOS * (1.0 + ola));    // Rango: 0 a 2*AMPLITUD
  }
  long objetivo = objetivoPolea;

  if (posActual == objetivo) return;

  unsigned long ahora = micros();
  if (ahora - ultimoPaso < INTERVALO_MIN_US) return;

  bool sube = (objetivo > posActual);
  int8_t dir = sube ? 1 : -1;
  if (dir != dirActual) {                                  // DIR solo al cambiar de sentido
    digitalWrite(PIN_DIR, (sube != INVERTIR_SENTIDO) ? HIGH : LOW);
    delayMicroseconds(5);                                  // tiempo de preparacion de DIR del A4988
    dirActual = dir;
  }

  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(ANCHO_PULSO_US);
  digitalWrite(PIN_STEP, LOW);

  posActual += sube ? 1 : -1;
  ultimoPaso = ahora;
}

void setup() {
  // --- Polea ---
  pinMode(PIN_STEP, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_EN, OUTPUT);
  pinMode(PIN_MS1, OUTPUT);
  pinMode(PIN_MS2, OUTPUT);
  pinMode(PIN_MS3, OUTPUT);

  bool ms1 = LOW, ms2 = LOW, ms3 = LOW;
  switch (MICROPASOS) {
    case 2:  ms1 = HIGH; break;
    case 4:  ms2 = HIGH; break;
    case 8:  ms1 = HIGH; ms2 = HIGH; break;
    case 16: ms1 = HIGH; ms2 = HIGH; ms3 = HIGH; break;
    default: break;  // 1 = paso completo
  }
  digitalWrite(PIN_MS1, ms1);
  digitalWrite(PIN_MS2, ms2);
  digitalWrite(PIN_MS3, ms3);
  digitalWrite(PIN_EN, HIGH);  // Driver DESHABILITADO durante la espera (motor libre, sin corriente)

  // --- Puentes H ---
  const uint8_t pinesTT[] = {IZQ_IN1, IZQ_IN2, IZQ_IN3, IZQ_IN4, DER_IN1, DER_IN2, DER_IN3, DER_IN4, PIN_PWM_TT};
  for (uint8_t p : pinesTT) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  analogWrite(PIN_PWM_TT, 0);   // arranca en 0; la rampa sube el PWM en cada movimiento

  // Resumen de la configuracion resultante
  Serial.begin(115200);
  Serial.print("Recorrido total (pasos): ");      Serial.println(2.0 * AMPLITUD_PASOS);
  float fMax = frecuenciaMaxima();
  float velPico = AMPLITUD_PASOS * TWO_PI * fMax;            // pasos/s a la frecuencia mas alta
  Serial.print("Barrido de frecuencias (Hz):");
  for (uint8_t i = 0; i < N_FRECUENCIAS; i++) { Serial.print(' '); Serial.print(FRECUENCIAS_HZ[i], 2); }
  Serial.println();
  float tBarrido = 0;
  for (uint8_t i = 0; i < N_FRECUENCIAS; i++) tBarrido += 1.0 / FRECUENCIAS_HZ[i];
  Serial.print("Duracion del barrido completo (s): "); Serial.println(tBarrido, 1);
  Serial.print("PWM de los motores TT (recta / giro): "); Serial.print(PWM_RECTO); Serial.print(" / "); Serial.println(PWM_GIRO);
  Serial.print("A la f maxima: velocidad pico (pasos/s): "); Serial.print(velPico);
  Serial.print(" = "); Serial.print(100.0 * velPico / VEL_MAX_PASOS_S, 0); Serial.println(" % del tope");
  Serial.print("A la f maxima: velocidad pico (mm/s): "); Serial.println(velPico / PASOS_POR_MM);
  Serial.print("A la f maxima: aceleracion pico (m/s2): ");
  Serial.println((velPico / PASOS_POR_MM) * (TWO_PI * fMax) / 1000.0, 3);
  Serial.print("A la f maxima: motor (rpm): "); Serial.println(velPico / (PASOS_VUELTA_MOTOR * MICROPASOS) * 60.0);
  if (velPico > 0.95 * VEL_MAX_PASOS_S) Serial.println("ADVERTENCIA: la f maxima pide mas del 95 % del tope de pulsos.");

  // --- Espera inicial: todo quieto (driver de la polea deshabilitado, TT apagados) ---
  pinMode(PIN_LED, OUTPUT);
  Serial.println("Arranque en 10 s...");
  unsigned long tEspera = millis();
  int ultimoSeg = -1;
  while (millis() - tEspera < T_ESPERA_INICIO_MS) {
    unsigned long t = millis() - tEspera;
    digitalWrite(PIN_LED, (t / 250) % 2);                 // parpadeo rapido = esperando
    int seg = (T_ESPERA_INICIO_MS - t + 999) / 1000;
    if (seg != ultimoSeg) { Serial.println(seg); ultimoSeg = seg; }
  }
  digitalWrite(PIN_LED, HIGH);                            // LED fijo = ciclo en marcha
  Serial.println("Inicio del ciclo");

  digitalWrite(PIN_EN, LOW);   // Habilita el driver (activo en LOW) justo al arrancar el ciclo
  delay(5);
  iniciarCiclo(millis());   // la onda arranca desde el extremo (fase 0) con la primera frecuencia
  iniciarTramo();       // tramo 0 (recta)
}

void loop() {
  actualizarZigZag();   // solo escribe pines al cambiar de estado (no frena al stepper)
  actualizarPolea(); actualizarRampa();
}
