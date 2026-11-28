// ===============================
//  Prueba NEMA 17 + TB6600 + Reducción variable
// ===============================

// Pines para TB6600
const int PUL_PIN = 2;   // PUL+ del TB6600
const int DIR_PIN = 3;   // DIR+ del TB6600
// ENA+ → a 5V, ENA- → GND (no usamos pin)

// --------- Parámetros del motor y transmisión ----------
const int   STEPS_PER_REV = 200;   // pasos básicos del NEMA17
const int   MICROSTEPS    = 8;    // microstepping del TB6600 (ej. 1/32)
float       GEAR_RATIO    = 16.0;  // <- aquí pruebas 1, 4, 16, 64, etc.

// Pasos por grado en el EJE DE SALIDA (después de la caja)
float STEPS_PER_DEG_OUT = (STEPS_PER_REV * MICROSTEPS * GEAR_RATIO) / 360.0;

// Posición actual y objetivo (en grados, eje de salida)
float q_actual = 0.0;
float q_target = 0.0;

// Velocidad: delay entre pulsos (HIGH y LOW)
int pulseDelayUs = 400;  // 1000 us → relativamente lento y suave

void setup() {
  Serial.begin(115200);
  Serial.println("Prueba TB6600 + NEMA17 + Reduccion");
  Serial.println("Manda un angulo (deg) y ENTER (ej: 90, -45, 180).");

  pinMode(PUL_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);

  digitalWrite(PUL_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
}

void loop() {
  if (Serial.available() > 0) {
    // Leer un número en float desde Serial
    float val = Serial.parseFloat();
    while (Serial.available() > 0) {
      char c = Serial.read();
      if (c == '\n') break;
    }

    q_target = val;

    Serial.print("Objetivo (deg eje salida): ");
    Serial.println(q_target);

    moverMotorHasta(q_target);
  }
}

// --------------------------------------
// Mueve el eje de salida desde q_actual hasta q_objetivo (ambos en grados)
// --------------------------------------
void moverMotorHasta(float q_objetivo) {
  float delta = q_objetivo - q_actual;

  // Sentido de giro
  if (delta > 0) {
    digitalWrite(DIR_PIN, HIGH);
  } else {
    digitalWrite(DIR_PIN, LOW);
  }

  // Pasos totales según Δθ_salida y la transmisión
  long pasos = labs((long)round(delta * STEPS_PER_DEG_OUT));

  Serial.print("Delta (deg salida): ");
  Serial.println(delta);
  Serial.print("Pasos a dar: ");
  Serial.println(pasos);

  for (long i = 0; i < pasos; i++) {
    digitalWrite(PUL_PIN, HIGH);
    delayMicroseconds(pulseDelayUs);
    digitalWrite(PUL_PIN, LOW);
    delayMicroseconds(pulseDelayUs);
  }

  q_actual = q_objetivo;

  Serial.print("Nueva posicion (deg salida): ");
  Serial.println(q_actual);
}

