#include <Preferences.h>   // NVS (flash interna)
#include <ESP32Servo.h>    // Librería de servo compatible con ESP32

// ---------------------
// Pines de drivers
// ---------------------
// q1 ahora va a TB6600 (STEP/DIR), pero los pines se mantienen:
const int dirPin1  = 3;   // -> TB6600 DIR+
const int stepPin1 = 8;   // -> TB6600 PUL+
// ENA+ del TB6600: lo dejas como en tu prueba (ej. a GND o 5V fijo)

// q2, q3, q4 siguen con sus drivers actuales:
const int dirPin2  = 9;
const int stepPin2 = 10;
const int dirPin3  = 13;
const int stepPin3 = 14;
const int dirPin4  = 15;
const int stepPin4 = 16;

static const int RX_PIN = 17;
static const int TX_PIN = 18;
static const uint32_t BAUD = 115200;

// ---------------------
// Gripper (servo)
// ---------------------
Servo gripper;
const int SERVO_PIN = 47;     // pin PWM válido en tu ESP32-S3
int ANGULO_ABIERTO  = 40;
int ANGULO_CERRADO  = 115;
int gripper_percent = 0;      // 0–100 %

int32_t acc[4]   = {0,0,0,0};   // acumulado multivuelta (en cuentas)
int16_t prev[4]  = {0,0,0,0};   // última lectura RAW de cada encoder
bool    havePrev = false;       // true cuando prev[] es válido
String  line_from_psoc;         // para <r0,r1,r2,r3> desde PSoC

// ratio[i] = relación mecánica encoder->junta (no microstepping del driver)
float ratio[4] = {16, 256, 256, 16};
float q[4] = {0,0,0,0};         // ángulos de junta (GRADOS)

// referencias de posición (GRADOS)
float q1_sp = 0.0f;
float q2_sp = 0.0f;
float q3_sp = 0.0f;
float q4_sp = 0.0f;

float v1,v2,v3,v4;
float e1,e2,e3,e4;
float k1,k2,k3,k4;

// Frecuencias mín/máx para PWM de pasos (Hz)
float min_freq = 600;   // velocidad mínima cuando hay error
float max_freq = 900;   // velocidad máxima

// === ETAPA A: control de frecuencia de envío de feedback ===
unsigned long lastFb = 0;
const unsigned long FB_PERIOD_MS = 20; // 50 Hz aprox.

// === ETAPA B: buffer para comandos CMD:... / GRIP:... desde PC/Raspberry ===
String line_from_pi;

// === NVS (flash) ===
Preferences prefs;

// Para detectar quietud y guardar una sola vez por parada
bool wasStill = false;
bool poseSavedThisStill = false;
unsigned long stillStart = 0;
const unsigned long STILL_SAVE_DELAY_MS = 2000;  // tiempo quieto antes de guardar (2s)


// ------------------------------------------------------
// Gripper helpers
// ------------------------------------------------------
void setGripperPercent(int porcentaje) {
  if (porcentaje < 0)   porcentaje = 0;
  if (porcentaje > 100) porcentaje = 100;
  gripper_percent = porcentaje;

  int angulo = map(porcentaje, 0, 100, ANGULO_ABIERTO, ANGULO_CERRADO);
  gripper.write(angulo);

  Serial.print("Gripper % = ");
  Serial.print(porcentaje);
  Serial.print("  -> Angulo = ");
  Serial.println(angulo);
}

void parseGripLine(const String &s) {
  // Esperamos algo tipo: "GRIP:30"
  String valStr = s.substring(5);    // quitar "GRIP:"
  valStr.trim();
  int porcentaje = valStr.toInt();
  setGripperPercent(porcentaje);
}


// ------------------------------------------------------
// Guardar estado en flash
// ------------------------------------------------------
void saveStateToFlash() {
  prefs.putBytes("acc",  acc,  sizeof(acc));
  prefs.putBytes("prev", prev, sizeof(prev));
  Serial.println("Estado (acc, prev) guardado en flash.");
}

// ------------------------------------------------------
// Cargar estado desde flash
// ------------------------------------------------------
void loadStateFromFlash() {
  size_t szAcc  = prefs.getBytesLength("acc");
  size_t szPrev = prefs.getBytesLength("prev");

  if (szAcc == sizeof(acc) && szPrev == sizeof(prev)) {
    prefs.getBytes("acc",  acc,  sizeof(acc));
    prefs.getBytes("prev", prev, sizeof(prev));
    havePrev = true;
    Serial.println("Estado cargado desde flash (acc, prev).");
  } else {
    Serial.println("Sin estado válido en flash, empezando desde cero.");
    havePrev = false;
    for (int i=0; i<4; ++i) {
      acc[i]  = 0;
      prev[i] = 0;
      q[i]    = 0.0f;
    }
  }
}


// ------------------------------------------------------
// Función para poner velocidades en los 4 motores
// (vale igual para A4988, TB6600, TMC, etc.)
// ------------------------------------------------------
void set_vel(float d1, float d2, float d3, float d4){

  // Usamos ratio[i] (relación mecánica) para pasar de velocidad en junta
  // a velocidad en el eje del motor (frecuencia de pasos)
  d1 = max(min(d1*ratio[0],max_freq),-max_freq);
  d2 = max(min(d2*ratio[1],max_freq),-max_freq);
  d3 = max(min(d3*ratio[2],max_freq),-max_freq);
  d4 = max(min(d4*ratio[3],max_freq),-max_freq);

  // Banda muerta de frecuencia para que no haya pasos superlentos
  if (d1 < min_freq && d1 > 0) d1 = min_freq;
  else if (d1 > -min_freq && d1 < 0) d1 = -min_freq;
  
  if (d2 < min_freq && d2 > 0) d2 = min_freq;
  else if (d2 > -min_freq && d2 < 0) d2 = -min_freq;
  
  if (d3 < min_freq && d3 > 0) d3 = min_freq;
  else if (d3 > -min_freq && d3 < 0) d3 = -min_freq;
  
  if (d4 < min_freq && d4 > 0) d4 = min_freq;
  else if (d4 > -min_freq && d4 < 0) d4 = -min_freq;

  digitalWrite(dirPin1, d1>0);
  digitalWrite(dirPin2, d2>0);
  digitalWrite(dirPin3, d3>0);
  digitalWrite(dirPin4, d4>0);

  // TB6600 en q1: simplemente recibe estos pulsos en PUL+
  ledcAttach(stepPin1, abs(d1), 12);
  ledcAttach(stepPin2, abs(d2), 12);
  ledcAttach(stepPin3, abs(d3), 12);
  ledcAttach(stepPin4, abs(d4), 12);

  ledcWrite(stepPin1, 2048*(d1!=0));
  ledcWrite(stepPin2, 2048*(d2!=0));
  ledcWrite(stepPin3, 2048*(d3!=0));
  ledcWrite(stepPin4, 2048*(d4!=0));
}


// ------------------------------------------------------
// Feedback hacia PC/Raspberry
// ------------------------------------------------------
void sendFeedbackToPi() {
  float q_rad[4];
  for (int i = 0; i < 4; ++i) {
    q_rad[i] = q[i] * PI / 180.0f;
  }

  String msg = "FB:base_limb01="   + String(q_rad[0], 4) +
               ";limb01_limb02="   + String(q_rad[1], 4) +
               ";limb02_limb03="   + String(q_rad[2], 4) +
               ";limb03_limb04="   + String(q_rad[3], 4) +
               "\n";

  Serial.print(msg);
}


// ------------------------------------------------------
// Ayuda para delta multivuelta
// ------------------------------------------------------
inline int16_t signedDelta(uint16_t curr, uint16_t prev) {
  int32_t d = (int32_t)curr - (int32_t)prev;
  d = ((d + 2048) & 0x0FFF) - 2048;
  return (int16_t)d;
}

// Parséa "<r0,r1,r2,r3>" desde PSoC
static bool parsePacket(const String& s, uint16_t out[4]) {
  if (s.length() < 7 || s[0] != '<' || s[s.length()-1] != '>') return false;
  int c1 = s.indexOf(',',1), c2 = s.indexOf(',',c1+1), c3 = s.indexOf(',',c2+1);
  if (c1<0||c2<0||c3<0) return false;
  long v0 = s.substring(1,   c1).toInt();
  long v1 = s.substring(c1+1,c2).toInt();
  long v2 = s.substring(c2+1,c3).toInt();
  long v3 = s.substring(c3+1,s.length()-1).toInt();
  if (v0<0||v0>4095||v1<0||v1>4095||v2<0||v2>4095||v3<0||v3>4095) return false;
  out[0]=v0; out[1]=v1; out[2]=v2; out[3]=v3; return true;
}


// ------------------------------------------------------
// Parsear comandos CMD:... (juntas) desde Serial
// ------------------------------------------------------
void parseCmdLine(const String &s) {
  if (!s.startsWith("CMD:")) {
    return;
  }

  String payload = s.substring(4); // quitar "CMD:"
  int start = 0;

  while (start < payload.length()) {
    int sep = payload.indexOf(';', start);
    if (sep == -1) sep = payload.length();
    String token = payload.substring(start, sep);

    int eq = token.indexOf('=');
    if (eq > 0) {
      String name   = token.substring(0, eq);
      String valStr = token.substring(eq + 1);
      float q_rad   = valStr.toFloat();
      float q_deg   = q_rad * 180.0f / PI;

      if (name == "base_limb01")        q1_sp = q_deg;
      else if (name == "limb01_limb02") q2_sp = q_deg;
      else if (name == "limb02_limb03") q3_sp = q_deg;
      else if (name == "limb03_limb04") q4_sp = q_deg;
    }

    start = sep + 1;
  }

  Serial.print("CMD recibido. q_sp (deg) = ");
  Serial.print(q1_sp); Serial.print(" ");
  Serial.print(q2_sp); Serial.print(" ");
  Serial.print(q3_sp); Serial.print(" ");
  Serial.println(q4_sp);
}


// ------------------------------------------------------
// Manejo de líneas desde Serial (PC/Raspberry)
// ------------------------------------------------------
void handleSerialFromPi() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      if (line_from_pi.startsWith("CMD:")) {
        parseCmdLine(line_from_pi);
      } else if (line_from_pi.startsWith("GRIP:")) {
        parseGripLine(line_from_pi);
      }
      line_from_pi = "";
    } else if (ch != '\r') {
      line_from_pi += ch;
    }
  }
}


// ------------------------------------------------------
// Setup
// ------------------------------------------------------
void setup() {
  Serial.begin(115200);
  Serial2.begin(BAUD, SERIAL_8N1, RX_PIN, TX_PIN);
  Serial.println("ESP32-S3 listo: esperando <r0,r1,r2,r3>, CMD:..., GRIP:...");

  pinMode(dirPin1, OUTPUT);
  pinMode(stepPin1, OUTPUT);
  pinMode(dirPin2, OUTPUT);
  pinMode(stepPin2, OUTPUT);
  pinMode(dirPin3, OUTPUT);
  pinMode(stepPin3, OUTPUT);
  pinMode(dirPin4, OUTPUT);
  pinMode(stepPin4, OUTPUT);

  // Gripper (servo)
  gripper.setPeriodHertz(50);
  gripper.attach(SERVO_PIN, 500, 2500);
  setGripperPercent(0);   // abierto

  q1_sp = 0.0f;
  q2_sp = 0.0f;
  q3_sp = 0.0f;
  q4_sp = 0.0f;

  prefs.begin("robotarm", false);
  loadStateFromFlash();
}


// ------------------------------------------------------
// Loop principal
// ------------------------------------------------------
void loop() {
  // Lectura desde PSoC (encoders)
  while (Serial2.available()) {
    char ch = (char)Serial2.read();
    if (ch == '\n') {
      uint16_t r[4];
      if (parsePacket(line_from_psoc, r)) {
        if (!havePrev) {
          for (int i=0;i<4;++i) prev[i]=r[i];
          havePrev = true;
        } else {
          for (int i=0;i<4;++i) {
            int16_t d = signedDelta(r[i], prev[i]);
            const double K = 360.0/4096.0;
            acc[i] += d;
            prev[i] = r[i];
            q[i] = acc[i] * K / ratio[i];   // ángulo de junta en GRADOS
          }
        }

        Serial.printf("A0 %.2f  A1 %.2f  A2 %.2f  A3 %.2f\n",
                      q[0], q[1], q[2], q[3]);

        if (havePrev) {
          unsigned long now = millis();
          if (now - lastFb >= FB_PERIOD_MS) {
            lastFb = now;
            sendFeedbackToPi();
          }
        }
      }
      line_from_psoc = "";
    } else if (ch != '\r') {
      line_from_psoc += ch;
    }
  }

  // Comandos desde PC/Raspberry
  handleSerialFromPi();

  // Control proporcional sobre las referencias q*_sp (GRADOS)
  k1 = 0.1;
  k2 = 1000.0;
  k3 = 1000.0;
  k4 = 1000.0;

  e1 = q1_sp - q[0];
  e2 = q2_sp - q[1];
  e3 = q3_sp - q[2];
  e4 = q4_sp - q[3];

  // Aquí sigue vigente "velocidad según distancia"
  v1 = -e1 * (abs(e1) > 0.3) * k1;
  v2 = -e2 * (abs(e2) > 0.3) * k2;
  v3 = -e3 * (abs(e3) > 0.3) * k3;
  v4 = -e4 * (abs(e4) > 0.3) * k4;

  set_vel(v1,v2,v3,v4);

  // Detección de brazo quieto → guardar en flash
  bool still = (abs(e1) <= 0.3 &&
                abs(e2) <= 0.2 &&
                abs(e3) <= 0.2 &&
                abs(e4) <= 0.3 &&
                havePrev);

  if (still) {
    if (!wasStill) {
      wasStill = true;
      stillStart = millis();
      poseSavedThisStill = false;
    }

    if (!poseSavedThisStill && (millis() - stillStart >= STILL_SAVE_DELAY_MS)) {
      saveStateToFlash();
      poseSavedThisStill = true;
    }
  } else {
    wasStill = false;
    poseSavedThisStill = false;
  }
}

