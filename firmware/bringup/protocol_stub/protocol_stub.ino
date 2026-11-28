#include <Arduino.h>

const uint8_t NUM_JOINTS = 4;
const float MAX_ANGLE = 1.5f;       // [rad]
const float STEP = 0.2f;           // incremento por ciclo [rad]
float angles[NUM_JOINTS] = {0, 0, 0, 0};

unsigned long lastSend = 0;
const unsigned long SEND_PERIOD_MS = 10000; // 20 Hz

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    delay(10); // esperar a que abra el puerto
  }

  Serial.println("=== ESP32-S3 TEST FB/CMD INICIADO ===");
  Serial.println("Enviando angulos falsos y esperando comandos tipo 'CMD:123.45'");
}

void sendFeedback() {
  // Actualizar ángulos 0..1.5 rad en forma de diente de sierra
  for (uint8_t i = 0; i < NUM_JOINTS; i++) {
    angles[i] += STEP;
    if (angles[i] > MAX_ANGLE) {
      angles[i] = 0.0f;
    }
  }

  // OJO: nombres EXACTAMENTE como en tu URDF
  String msg = "FB:base_limb01="   + String(angles[0], 4) +
               ";limb01_limb02="   + String(angles[1], 4) +
               ";limb02_limb03="   + String(angles[2], 4) +
               ";limb03_limb04="   + String(angles[3], 4) +
               "\n";

  Serial.print(msg);
}

void readCommands() {
  while (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() == 0) {
      return;
    }

    Serial.print("Recibido desde Raspberry (crudo): ");
    Serial.println(line);

    if (line.startsWith("CMD:")) {
      String valueStr = line.substring(4); // después de "CMD:"
      float value = valueStr.toFloat();
      Serial.print("Valor numerico interpretado: ");
      Serial.println(value, 4);
    }
  }
}

void loop() {
  unsigned long now = millis();

  if (now - lastSend >= SEND_PERIOD_MS) {
    lastSend = now;
    sendFeedback();
  }

  readCommands();
}

