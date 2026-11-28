static const int RX_PIN = 17; 
static const int TX_PIN = 18;  
static const uint32_t BAUD = 115200;

int32_t acc[4]   = {0,0,0,0};   // acumulado multivuelta (en cuentas)
int16_t prev[4]  = {0,0,0,0};
bool    havePrev = false;
String  line;

void setup() {
  Serial.begin(115200);                         // debug
  Serial2.begin(BAUD, SERIAL_8N1, RX_PIN, TX_PIN); // RX desde PSoC
  Serial.println("ESP32-S3 listo: esperando <r0,r1,r2,r3>");
}

inline int16_t signedDelta(uint16_t curr, uint16_t prev) {
  int32_t d = (int32_t)curr - (int32_t)prev;
  d = ((d + 2048) & 0x0FFF) - 2048; // delta en [-2048, +2047]
  return (int16_t)d;
}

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

void loop() {
  while (Serial2.available()) {
    char ch = (char)Serial2.read();
    if (ch == '\n') {
      uint16_t r[4];
      if (parsePacket(line, r)) {
        if (!havePrev) {
          for (int i=0;i<4;++i) prev[i]=r[i];
          havePrev = true;
        } else {
          for (int i=0;i<4;++i) {
            int16_t d = signedDelta(r[i], prev[i]);
            acc[i] += d;     // cuentas acumuladas multivuelta
            prev[i] = r[i];
          }
        }
        // Ejemplo: mostrar en grados
        const double K = 360.0/4096.0;
        Serial.printf("A0 %.2f  A1 %.2f  A2 %.2f  A3 %.2f\n",
          acc[0]*K, acc[1]*K, acc[2]*K, acc[3]*K);
      }
      line = "";
    } else if (ch != '\r') {
      line += ch;
    }
  }
}

