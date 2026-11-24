// Simulación de oleaje con stepper + A4988 (mesa de tijera, transmisión por banda)
// Onda senoidal pura. La posición 0 es un EXTREMO del recorrido: coloque la mesa en ese extremo antes de energizar.

// --- Pines ---
const uint8_t PIN_STEP = 5;
const uint8_t PIN_DIR  = 3;
const uint8_t PIN_EN   = 8;
const uint8_t PIN_MS1  = 9;   // M0
const uint8_t PIN_MS2  = 10;  // M1
const uint8_t PIN_MS3  = 11;  // M2

// --- Mecánica (AJUSTAR a su montaje) ---
const float PASOS_VUELTA_MOTOR = 200.0;  // Motor de 1.8°
const int   MICROPASOS         = 16;     // 1, 2, 4, 8 o 16
const int   DIENTES_POLEA      = 20;     // Dientes de la polea del motor
const float PASO_BANDA_MM      = 2.0;    // GT2 = 2 mm
const float CARRERA_MM         = 230.0;  // Recorrido usado (carrera real ≈ 240 mm, con margen)
const bool  INVERTIR_SENTIDO   = true;   // Cambiar si el primer movimiento va hacia el tope

// --- Oleaje ---
const float FRACCION_VEL_MAX = 1.0;  // 0.70 = 70% de la velocidad máxima (no superar 1.0)

// --- Límites del motor ---
const unsigned long INTERVALO_MIN_US = 400;  // Máx. 2500 pasos/s
const unsigned int  ANCHO_PULSO_US   = 5;

// --- Cálculos derivados ---
const float MM_POR_VUELTA   = DIENTES_POLEA * PASO_BANDA_MM;
const float PASOS_POR_MM    = PASOS_VUELTA_MOTOR * MICROPASOS / MM_POR_VUELTA;
const float AMPLITUD_PASOS  = (CARRERA_MM / 2.0) * PASOS_POR_MM;  // Mitad del recorrido
const float VEL_MAX_PASOS_S = 1000000.0 / INTERVALO_MIN_US;

// Para x(t) = A(1 - cos(w t)), la velocidad pico es A*w; se despeja el periodo
const float VEL_PICO_PASOS_S = FRACCION_VEL_MAX * VEL_MAX_PASOS_S;
const float PERIODO_S        = TWO_PI * AMPLITUD_PASOS / VEL_PICO_PASOS_S;
const unsigned long PERIODO_MS = (unsigned long)(PERIODO_S * 1000.0 + 0.5);

long posActual = 0;              // 0 = extremo de arranque
unsigned long ultimoPaso = 0;

void setup() {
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
  digitalWrite(PIN_EN, LOW);   // Habilita el driver (activo en LOW)

  // Resumen de la configuración resultante
  Serial.begin(115200);
  Serial.print("Recorrido total (pasos): ");      Serial.println(2.0 * AMPLITUD_PASOS);
  Serial.print("Periodo de la onda (s): ");       Serial.println(PERIODO_S);
  Serial.print("Velocidad pico (pasos/s): ");     Serial.println(VEL_PICO_PASOS_S);
  Serial.print("Velocidad pico (mm/s): ");        Serial.println(VEL_PICO_PASOS_S / PASOS_POR_MM);
  Serial.print("Velocidad pico del motor (rpm): "); Serial.println(VEL_PICO_PASOS_S / (PASOS_VUELTA_MOTOR * MICROPASOS) * 60.0);
  if (FRACCION_VEL_MAX > 1.0) Serial.println("ADVERTENCIA: FRACCION_VEL_MAX supera el limite de pulsos.");
}

void loop() {
  // Fase normalizada (0 a 1) calculada con enteros para evitar pérdida de precisión en marchas largas
  float fase = (millis() % PERIODO_MS) / (float)PERIODO_MS;

  // Con -cos la onda parte del mínimo (extremo) con velocidad cero
  float ola = -cos(TWO_PI * fase);                       // Rango: -1 a 1
  long objetivo = lround(AMPLITUD_PASOS * (1.0 + ola));  // Rango: 0 a 2*AMPLITUD

  if (posActual == objetivo) return;

  unsigned long ahora = micros();
  if (ahora - ultimoPaso < INTERVALO_MIN_US) return;

  bool sube = (objetivo > posActual);
  digitalWrite(PIN_DIR, (sube != INVERTIR_SENTIDO) ? HIGH : LOW);
  delayMicroseconds(5);

  digitalWrite(PIN_STEP, HIGH);
  delayMicroseconds(ANCHO_PULSO_US);
  digitalWrite(PIN_STEP, LOW);

  posActual += sube ? 1 : -1;
  ultimoPaso = ahora;
}