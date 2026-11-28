#include <Arduino.h>
#include <Wire.h> // I2C

// -----------------------------
// AS5600 (I2C address = 0x36)
// -----------------------------
/*
I2C pins usados:
- STM32: SDA = PB7, SCL = PB6
- Arduino AVR (Uno/Nano): SDA=A4, SCL=A5 (por defecto)
*/

// -----------------------------
// Variables de estado
// -----------------------------
int magnetStatus = 0; // estado del imán (MD, ML, MH)

int lowbyte;           // raw angle 7:0
word highbyte;         // raw angle 11:8 (en el high byte)
int rawAngle;          // 0..4095
float degAngle;        // ángulo en grados

int quadrantNumber, previousquadrantNumber;
float numberofTurns = 0;
float correctedAngle = 0;
float startAngle = 0;
float totalAngle = 0;
float previoustotalAngle = 0;

unsigned long DisplayTimer = 0;  // temporizador para refrescar salida
const unsigned long DISPLAY_PERIOD_MS = 100; // igual que antes (100 ms)

// -----------------------------
// Prototipos
// -----------------------------
void ReadRawAngle();
void correctAngle();
void checkQuadrant();
void checkMagnetPresence();
void refreshDisplay();

void setup() {
  Serial.begin(115200);

  // ---------- I2C: fija pines según placa ----------
  // En STM32 (STM32duino), fija PB7/PB6; en AVR se ignoran (A4/A5 por defecto)
  #if defined(ARDUINO_ARCH_STM32)
    Wire.setSDA(PB7);
    Wire.setSCL(PB6);
  #endif

  Wire.begin();
  Wire.setClock(800000L); // 800 kHz como en tu código original

  // Bloquea hasta tener el imán correcto
  checkMagnetPresence();

  // Calibra punto de arranque
  ReadRawAngle();
  startAngle = degAngle;

  // Mensaje de bienvenida por consola
  Serial.println(F("Welcome!"));
  Serial.println(F("AS5600 - Console mode"));
  Serial.println(F("----------------------"));
  DisplayTimer = millis();
}

void loop() {
  ReadRawAngle();    // lee ángulo crudo
  correctAngle();    // taring (corrige con startAngle)
  checkQuadrant();   // maneja cuadrantes y vueltas
  refreshDisplay();  // muestra por Serial cuando cambie
  // delay(100); // opcional
}

// -----------------------------
// Lectura del AS5600 (raw angle)
// -----------------------------
void ReadRawAngle() {
  // 0x0D -> low  (7:0)
  Wire.beginTransmission(0x36);
  Wire.write(0x0D);
  Wire.endTransmission();
  Wire.requestFrom(0x36, 1);
  while (Wire.available() == 0);
  lowbyte = Wire.read();

  // 0x0C -> high (11:8)
  Wire.beginTransmission(0x36);
  Wire.write(0x0C);
  Wire.endTransmission();
  Wire.requestFrom(0x36, 1);
  while (Wire.available() == 0);
  highbyte = Wire.read();

  highbyte = highbyte << 8;       // desplaza nibble alto
  rawAngle = highbyte | lowbyte;  // 12 bits combinados

  // 360 / 4096 = 0.087890625
  degAngle = rawAngle * 0.087890625f;
}

// -----------------------------
// Taring (corrige con startAngle)
// -----------------------------
void correctAngle() {
  correctedAngle = degAngle - startAngle;
  if (correctedAngle < 0) correctedAngle += 360.0f;
}

// -----------------------------
// Cuadrantes y vueltas
// -----------------------------
void checkQuadrant() {
  // Q1
  if (correctedAngle >= 0 && correctedAngle <= 90) quadrantNumber = 1;
  // Q2
  if (correctedAngle > 90 && correctedAngle <= 180) quadrantNumber = 2;
  // Q3
  if (correctedAngle > 180 && correctedAngle <= 270) quadrantNumber = 3;
  // Q4
  if (correctedAngle > 270 && correctedAngle < 360) quadrantNumber = 4;

  if (quadrantNumber != previousquadrantNumber) {
    if (quadrantNumber == 1 && previousquadrantNumber == 4) numberofTurns++;  // 4->1: CW
    if (quadrantNumber == 4 && previousquadrantNumber == 1) numberofTurns--;  // 1->4: CCW
    previousquadrantNumber = quadrantNumber;
  }

  totalAngle = (numberofTurns * 360.0f) + correctedAngle;
}

// -----------------------------
// Verifica presencia del imán
// -----------------------------
void checkMagnetPresence() {
  // Bloquea hasta que MD=1 (magnet detected OK)
  while ((magnetStatus & 32) != 32) { // bit MD (0b00100000)
    magnetStatus = 0;

    Wire.beginTransmission(0x36);
    Wire.write(0x0B); // Status: MD ML MH
    Wire.endTransmission();
    Wire.requestFrom(0x36, 1);
    while (Wire.available() == 0);
    magnetStatus = Wire.read();

    // Puedes descomentar para depurar:
    // Serial.print(F("Magnet status (BIN): "));
    // Serial.println(magnetStatus, BIN);
  }

  Serial.println(F("Magnet found!"));
}

// -----------------------------
// “Refresh” de pantalla -> Serial
// -----------------------------
void refreshDisplay() {
  if (millis() - DisplayTimer > DISPLAY_PERIOD_MS) {
    if (totalAngle != previoustotalAngle) {
      // Borra línea no es necesario en Serial, solo imprime el nuevo valor
      Serial.print(F("Total angle: "));
      Serial.println(totalAngle, 2); // 2 decimales como en el OLED original
      DisplayTimer = millis();
      previoustotalAngle = totalAngle;
    }
  }
}
