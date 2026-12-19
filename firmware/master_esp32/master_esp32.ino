/*
  ============================================================
  ROBOT ESCOLAR - ESP32 PRINCIPAL  (MASTER)
  ============================================================
  Es el unico que decide. Los demas controladores obedecen o reportan:

    Celular Android --(Bluetooth SPP)--> MASTER   (el celular da ordenes de alto nivel)
    ESP32 sensores  --(UART, paquete)--> MASTER   (ESCLAVO 1: solo mide y reporta)
    MASTER --(UART, comandos)--> Placa hoverboard (ESCLAVO 2: solo mueve los motores)

  SENSORES Y ACTUADORES QUE USA ESTE CONTROLADOR
    - 1 IMU MPU6050 (I2C)               inclinacion / vuelco
    - 4 bumpers (microinterruptores NC) 0,1 = frente; 2,3 = atras
    - 1 reed switch                     puerta del cajon
    - 1 divisor de tension (ADC)        voltaje de bateria (respaldo)
    - 1 NTC 10k (ADC)                   temperatura de bateria
    - Contactor DC (rele/MOSFET)        corta la potencia a la placa del hoverboard
    - Cerradura del cajon (MOSFET)
    - Driver BTS7960 del cepillo
    - Buzzer + 1 LED WS2812 de estado

  SEGURIDAD
    - El paro de emergencia fisico y su rele van en HARDWARE, independientes de este codigo.
    - Si el celular o el esclavo de sensores dejan de hablar, el robot se detiene.
    - El cepillo solo gira con la zona de la boca despejada (ToF) y sin fallas.

  PLACA: "ESP32 Dev Module" (ESP32 clasico, con Bluetooth Classic).
  Core Arduino-ESP32 2.0.x o 3.x. No requiere librerias externas.
  ============================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include "BluetoothSerial.h"
#include "robot_protocol.h"

#if !defined(CONFIG_BT_ENABLED) || !defined(CONFIG_BLUEDROID_ENABLED)
#error "Usa una placa ESP32 clasica (ESP32 Dev Module) con Bluetooth Classic habilitado"
#endif

// ======================= PINES =======================
#define PIN_HOVER_RX   16   // RX2 <- TX de la placa hoverboard
#define PIN_HOVER_TX   17   // TX2 -> RX de la placa hoverboard
#define PIN_SLAVE_RX   26   // <- TX (GPIO17) del ESP32 de sensores
#define PIN_SLAVE_TX   27   // -> RX (GPIO16) del ESP32 de sensores
#define PIN_SDA        21
#define PIN_SCL        22
const uint8_t PIN_BUMP[4] = {13, 14, 23, 25};   // 0,1 frente; 2,3 atras
#define PIN_REED       33
#define PIN_CONTACTOR   4   // HIGH = contactor cerrado (potencia a motores)
#define PIN_LOCK        5   // HIGH = cerradura abierta
#define PIN_BRUSH_EN   32   // R_EN y L_EN del BTS7960 unidos
#define PIN_BRUSH_R    18   // RPWM
#define PIN_BRUSH_L    19   // LPWM (siempre LOW)
#define PIN_BUZZER      2
#define PIN_LED        15   // WS2812
#define PIN_BATT_ADC   35   // divisor 100k / 6.8k
#define PIN_NTC_ADC    34   // 3V3 - 10k - [ADC] - NTC 10k - GND

// ======================= OPCIONES =======================
#define USE_NTC        1    // 0 mientras pruebas sin el sensor de temperatura
#define INVERT_SPEED   false  // cambia si "adelante" va hacia atras
#define INVERT_STEER   false

// ======================= LIMITES (CALIBRAR) =======================
// Unidades del hoverboard (-1000..1000). Ajusta SPEED_TRAVEL_MAX hasta medir
// 0.8 m/s con cinta metrica y cronometro, con las ruedas en el suelo.
const int16_t SPEED_TRAVEL_MAX = 300;                       // ~0.8 m/s
const int16_t SPEED_CLEAN_MAX  = SPEED_TRAVEL_MAX * 3 / 8;  // ~0.3 m/s
const int16_t STEER_MAX        = 150;
const int16_t ACCEL_STEP       = 8;    // cambio maximo por ciclo de 20 ms al acelerar
const int16_t DECEL_STEP       = 30;   // al frenar

const float    TILT_STOP_DEG   = 15.0f;  // en rampa del 10 % ya ves ~6 grados normales
const float    TILT_CUT_DEG    = 35.0f;  // robot caido: se abre el contactor
const uint16_t US_STOP_CM      = 30;
const uint16_t US_SLOW_CM      = 100;
const uint16_t TOF_CLEAR_MM    = 1000;   // zona de la boca debe estar libre
const uint16_t BRUSH_MIN_FRONT_CM = 60;
const float    BAT_LOW_V       = 32.0f;  // hoverboard 10S: 36 V nominal
const float    BAT_TEMP_MAX_C  = 55.0f;

const uint32_t PHONE_TIMEOUT_MS = 500;
const uint32_t SLAVE_TIMEOUT_MS = 300;
const uint32_t HOVER_TIMEOUT_MS = 500;
const uint32_t LOCK_OPEN_MS     = 5000;
const uint32_t BRUSH_CLEAR_MS   = 500;   // tiempo despejado antes de encender el cepillo

// ======================= FALLAS =======================
enum : uint8_t {
  F_TILT      = 1,    // latcheada: inclinacion excesiva
  F_BATT_TEMP = 2,    // latcheada: bateria caliente o NTC desconectado
  F_BATT_LOW  = 4,    // viva: bateria baja
  F_NO_PHONE  = 8,    // viva: sin heartbeat del celular
  F_NO_SLAVE  = 16,   // viva: sin datos del ESP32 de sensores
  F_NO_HOVER  = 32,   // viva: sin feedback de la placa del hoverboard
  F_IMU       = 64    // viva: IMU sin datos
};

// ======================= ESTADO =======================
HardwareSerial &HoverSerial = Serial2;
HardwareSerial &SlaveSerial = Serial1;
BluetoothSerial SerialBT;

FrameRx<HoverFeedback> hoverRx(HOVER_START_FRAME);
FrameRx<SensorPacket>  slaveRx(SENSOR_START_FRAME);
HoverFeedback hoverFb;
SensorPacket  sens;

uint32_t lastHoverMs = 0, lastSlaveMs = 0, lastPhoneMs = 0;

// ordenes del celular
int16_t cmdSpeed = 0, cmdSteer = 0;      // -1000..1000 (por mil del maximo)
bool    brushRequested = false;

// fallas
uint8_t faultsLatched = 0, faultsLive = 0;
bool    contactorCut = false;
bool    bootDone = false;

// IMU
const uint8_t MPU_ADDR = 0x68;
bool  imuCalibrated = false, imuOk = false;
uint8_t imuFail = 0;
float offRoll = 0, offPitch = 0, gyroBx = 0, gyroBy = 0;
float angRoll = 0, angPitch = 0, tiltDeg = 0;
uint32_t lastImuUs = 0;

// otros sensores
bool  bumpPressed[4] = {false, false, false, false};
uint8_t bumpCnt[4]   = {0, 0, 0, 0};
bool  doorClosed = true;
float battV = 0, battTempC = NAN;

// actuadores
int16_t curSpeed = 0, curSteer = 0;
bool    brushOn = false;
uint32_t brushClearSince = 0;
bool    lockOpen = false;
uint32_t lockOpenAt = 0;

// temporizadores
uint32_t tFast = 0, tCtl = 0, tTel = 0, tSlow = 0, tDbg = 0;

// ======================= UTILIDADES =======================
static inline uint16_t min16(uint16_t a, uint16_t b) { return a < b ? a : b; }

uint16_t usCm(uint8_t i) {                    // error de sensor = 0 (bloquea: a prueba de fallos)
  uint16_t v = sens.us_cm[i];
  return (v == US_ERROR) ? 0 : v;
}
uint16_t frontMinCm() { return min16(usCm(0), min16(usCm(1), usCm(2))); }

bool tofClear() {
  for (uint8_t i = 0; i < N_TOF; i++) {
    uint16_t d = sens.tof_mm[i];
    if (d == TOF_ERROR || d < TOF_CLEAR_MM) return false;
  }
  return true;
}
uint16_t tofMinMm() {
  uint16_t m = 0xFFFF;
  for (uint8_t i = 0; i < N_TOF; i++) m = min16(m, sens.tof_mm[i]);
  return m;
}

float distScale(uint16_t cm) {
  if (cm <= US_STOP_CM) return 0.0f;
  if (cm >= US_SLOW_CM) return 1.0f;
  return (cm - US_STOP_CM) / (float)(US_SLOW_CM - US_STOP_CM);
}

bool motionAllowed() { return faultsLatched == 0 && faultsLive == 0 && !contactorCut; }

// ======================= IMU MPU6050 =======================
struct ImuSample { float accRoll, accPitch, gx, gy; };

int16_t rd16() { uint8_t h = Wire.read(); uint8_t l = Wire.read(); return (int16_t)((h << 8) | l); }

bool imuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);  Wire.write(0x00);          // sale de sleep
  return Wire.endTransmission() == 0;
}

bool imuRead(ImuSample &s) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (size_t)14) != 14) return false;
  int16_t ax = rd16();
  int16_t ay = rd16();
  int16_t az = rd16();
  rd16();                                        // temperatura (no se usa)
  int16_t gx = rd16();
  int16_t gy = rd16();
  rd16();                                        // gz (no se usa)
  float fx = ax / 16384.0f, fy = ay / 16384.0f, fz = az / 16384.0f;   // +-2 g
  s.accRoll  = atan2f(fy, fz) * RAD_TO_DEG;
  s.accPitch = atan2f(-fx, sqrtf(fy * fy + fz * fz)) * RAD_TO_DEG;
  s.gx = gx / 131.0f;                                                  // +-250 deg/s
  s.gy = gy / 131.0f;
  return true;
}

// Enciende el robot SIEMPRE en piso plano y quieto: eso define el "cero".
bool imuCalibrate() {
  const int N = 200;
  double sr = 0, sp = 0, sgx = 0, sgy = 0;
  int ok = 0;
  for (int i = 0; i < N; i++) {
    ImuSample s;
    if (imuRead(s)) { sr += s.accRoll; sp += s.accPitch; sgx += s.gx; sgy += s.gy; ok++; }
    delay(5);
  }
  if (ok < N / 2) return false;
  offRoll = sr / ok;  offPitch = sp / ok;
  gyroBx = sgx / ok;  gyroBy = sgy / ok;
  angRoll = angPitch = 0;
  lastImuUs = micros();
  return true;
}

void imuStep() {
  if (!imuCalibrated) { imuOk = false; return; }
  ImuSample s;
  if (!imuRead(s)) { if (imuFail < 255) imuFail++; imuOk = imuFail < 20; return; }
  imuFail = 0;  imuOk = true;
  uint32_t nowUs = micros();
  float dt = (nowUs - lastImuUs) * 1e-6f;
  lastImuUs = nowUs;
  if (dt > 0.1f) dt = 0.1f;
  // filtro complementario: gyro a corto plazo, acelerometro a largo plazo
  angRoll  = 0.98f * (angRoll  + (s.gx - gyroBx) * dt) + 0.02f * (s.accRoll  - offRoll);
  angPitch = 0.98f * (angPitch + (s.gy - gyroBy) * dt) + 0.02f * (s.accPitch - offPitch);
  tiltDeg = max(fabsf(angRoll), fabsf(angPitch));
}

// ======================= BUMPERS / SENSORES LENTOS =======================
// Contacto NC a GND con pull-up: normal = LOW; presionado o cable roto = HIGH (a prueba de fallos)
void bumpersStep() {
  for (uint8_t i = 0; i < 4; i++) {
    if (digitalRead(PIN_BUMP[i]) == HIGH) { if (bumpCnt[i] < 3) bumpCnt[i]++; }
    else bumpCnt[i] = 0;
    bumpPressed[i] = bumpCnt[i] >= 3;           // 3 lecturas = 30 ms
  }
  doorClosed = (digitalRead(PIN_REED) == LOW);
}

float readNtcC() {
  uint32_t mv = analogReadMilliVolts(PIN_NTC_ADC);
  if (mv < 50 || mv > 3200) return NAN;          // abierto o en corto
  float r = 10000.0f * mv / (3300.0f - mv);
  float k = 1.0f / (1.0f / 298.15f + logf(r / 10000.0f) / 3950.0f);   // beta 3950
  return k - 273.15f;
}
float readBattAdcV() { return analogReadMilliVolts(PIN_BATT_ADC) / 1000.0f * 15.7f; }  // (100k+6.8k)/6.8k

void slowSensorsStep(uint32_t now) {
  if (now - tSlow < 500) return;
  tSlow = now;
  battTempC = readNtcC();
  bool hoverRecent = lastHoverMs && (now - lastHoverMs) < HOVER_TIMEOUT_MS;
  battV = hoverRecent ? hoverFb.batVoltage / 100.0f : readBattAdcV();
}

// ======================= FALLAS =======================
void evaluateFaults(uint32_t now) {
  uint8_t live = 0;
  if (!(lastPhoneMs && now - lastPhoneMs <= PHONE_TIMEOUT_MS)) live |= F_NO_PHONE;
  if (!(lastSlaveMs && now - lastSlaveMs <= SLAVE_TIMEOUT_MS)) live |= F_NO_SLAVE;
  if (now - lastHoverMs > HOVER_TIMEOUT_MS)                     live |= F_NO_HOVER;
  if (!imuOk)                                                   live |= F_IMU;
  if (battV < BAT_LOW_V)                                        live |= F_BATT_LOW;
  faultsLive = live;

  if (imuOk && tiltDeg >= TILT_STOP_DEG) faultsLatched |= F_TILT;
  if (imuOk && tiltDeg >= TILT_CUT_DEG)  contactorCut = true;
#if USE_NTC
  if (isnan(battTempC) || battTempC >= BAT_TEMP_MAX_C) { faultsLatched |= F_BATT_TEMP; contactorCut = true; }
#endif
}

void tryReset() {
  bool tiltOk = imuOk && tiltDeg < TILT_STOP_DEG * 0.5f;
  bool tempOk = true;
#if USE_NTC
  tempOk = !isnan(battTempC) && battTempC < BAT_TEMP_MAX_C - 5.0f;
#endif
  if (tiltOk && tempOk) {
    faultsLatched = 0;
    contactorCut = false;
    cmdSpeed = cmdSteer = 0;
    brushRequested = false;
  }
}

// ======================= HOVERBOARD =======================
void sendHover(int16_t speed, int16_t steer) {
  HoverCmd c;
  c.start = HOVER_START_FRAME;
  c.steer = steer;
  c.speed = speed;
  c.checksum = frameChecksum(c);
  HoverSerial.write((const uint8_t *)&c, sizeof(c));
}

int16_t rampTo(int16_t cur, int16_t tgt) {
  bool accelerating = abs(tgt) > abs(cur) && (cur == 0 || (cur > 0) == (tgt > 0));
  int16_t step = accelerating ? ACCEL_STEP : DECEL_STEP;
  if (tgt > cur) { cur += step; if (cur > tgt) cur = tgt; }
  else           { cur -= step; if (cur < tgt) cur = tgt; }
  return cur;
}

void controlStep() {
  bool allowed = motionAllowed();
  int16_t limit = brushRequested ? SPEED_CLEAN_MAX : SPEED_TRAVEL_MAX;
  int16_t tgtSpeed = (int16_t)((int32_t)cmdSpeed * limit / 1000);
  int16_t tgtSteer = (int16_t)((int32_t)cmdSteer * STEER_MAX / 1000);

  if (!allowed) { tgtSpeed = 0; tgtSteer = 0; }

  if (tgtSpeed > 0) {                                   // adelante (lado de la boca)
    if (bumpPressed[0] || bumpPressed[1]) tgtSpeed = 0;
    else tgtSpeed = (int16_t)(tgtSpeed * distScale(frontMinCm()));
  } else if (tgtSpeed < 0) {                            // atras
    if (bumpPressed[2] || bumpPressed[3]) tgtSpeed = 0;
    else tgtSpeed = (int16_t)(tgtSpeed * distScale(usCm(3)));
  }

  if (!allowed) { curSpeed = 0; curSteer = 0; }         // parada inmediata
  else { curSpeed = rampTo(curSpeed, tgtSpeed); curSteer = rampTo(curSteer, tgtSteer); }

  sendHover(INVERT_SPEED ? -curSpeed : curSpeed, INVERT_STEER ? -curSteer : curSteer);
}

// ======================= CEPILLO Y CERRADURA =======================
void brushStep(uint32_t now) {
  bool allowed = motionAllowed();
  if (!allowed) brushRequested = false;                 // tras una falla hay que volver a pedirlo

  bool safe = allowed && tofClear() && frontMinCm() >= BRUSH_MIN_FRONT_CM &&
              abs(curSpeed) <= SPEED_CLEAN_MAX + 5 && tiltDeg < TILT_STOP_DEG * 0.7f;

  if (!(brushRequested && safe)) {
    brushOn = false;                                    // apagado inmediato
    brushClearSince = 0;
  } else {
    if (brushClearSince == 0) brushClearSince = now;
    if (now - brushClearSince >= BRUSH_CLEAR_MS) brushOn = true;   // arranca solo si estuvo despejado
  }
  digitalWrite(PIN_BRUSH_L, LOW);
  digitalWrite(PIN_BRUSH_EN, brushOn ? HIGH : LOW);
  digitalWrite(PIN_BRUSH_R,  brushOn ? HIGH : LOW);
}

void lockStep(uint32_t now) {
  if (lockOpen && now - lockOpenAt >= LOCK_OPEN_MS) lockOpen = false;
  digitalWrite(PIN_LOCK, lockOpen ? HIGH : LOW);
}

// ======================= COMUNICACION =======================
void pollHover() {
  while (HoverSerial.available()) {
    if (hoverRx.feed((uint8_t)HoverSerial.read(), hoverFb)) lastHoverMs = millis();
  }
}
void pollSlave() {
  while (SlaveSerial.available()) {
    if (slaveRx.feed((uint8_t)SlaveSerial.read(), sens)) lastSlaveMs = millis();
  }
}

// Comandos del celular (texto, una linea terminada en \n):
//   PING                 heartbeat (enviar cada 200 ms)
//   DRV,<vel>,<giro>     -1000..1000 (por mil del maximo). Positivo = adelante / giro derecha
//   BRUSH,<0|1>          cepillo
//   LOCK,1               abre el cajon 5 s (solo con el robot detenido)
//   STOP                 detiene y apaga el cepillo
//   RESET                limpia fallas si la causa ya paso
void handleLine(char *line) {
  char *cmd = strtok(line, ",");
  if (!cmd) return;
  lastPhoneMs = millis();
  if (!strcmp(cmd, "DRV")) {
    char *a = strtok(NULL, ","), *b = strtok(NULL, ",");
    if (a && b) {
      cmdSpeed = constrain(atoi(a), -1000, 1000);
      cmdSteer = constrain(atoi(b), -1000, 1000);
    }
  } else if (!strcmp(cmd, "BRUSH")) {
    char *a = strtok(NULL, ",");
    if (a) brushRequested = (atoi(a) != 0);
  } else if (!strcmp(cmd, "LOCK")) {
    if (curSpeed == 0 && !lockOpen) { lockOpen = true; lockOpenAt = millis(); }
  } else if (!strcmp(cmd, "STOP")) {
    cmdSpeed = cmdSteer = 0;
    brushRequested = false;
  } else if (!strcmp(cmd, "RESET")) {
    tryReset();
  }
}

void pollPhone() {
  static char buf[48];
  static uint8_t n = 0;
  while (SerialBT.available()) {
    char c = (char)SerialBT.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) { buf[n] = 0; handleLine(buf); n = 0; }
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;                                            // linea demasiado larga: descartar
    }
  }
}

void telemetry() {
  if (!SerialBT.hasClient()) return;
  // TEL,latch,live,bat_V,bat_C,tilt,frontCm,backCm,tofMinMm,brush,doorClosed,lockOpen
  SerialBT.printf("TEL,%d,%d,%.2f,%.1f,%.1f,%d,%d,%d,%d,%d,%d\n",
                  (int)faultsLatched, (int)faultsLive, battV, battTempC, tiltDeg,
                  (int)frontMinCm(), (int)usCm(3), (int)tofMinMm(),
                  (int)brushOn, (int)doorClosed, (int)lockOpen);
}

// ======================= AVISOS =======================
void outputsStep(uint32_t now) {
  digitalWrite(PIN_CONTACTOR, (bootDone && !contactorCut) ? HIGH : LOW);

  bool beep = false;
  if (faultsLatched)               beep = (now % 1000) < 200;                // 1 pitido/s
  else if (faultsLive & ~F_NO_PHONE) beep = (now % 2000) < 80;               // aviso corto
  else if (curSpeed < 0)           beep = (now % 800) < 400;                 // retroceso
  digitalWrite(PIN_BUZZER, beep ? HIGH : LOW);

  static uint32_t lastColor = 0xFFFFFFFF;
  uint32_t color;
  if (faultsLatched)                color = 0xFF0000;   // rojo
  else if (faultsLive & ~F_NO_PHONE) color = 0xFFA000;  // ambar
  else if (faultsLive & F_NO_PHONE) color = 0x0000FF;   // azul: esperando al celular
  else if (brushOn)                 color = 0x00FFFF;   // cian: limpiando
  else                              color = 0x00FF00;   // verde
  if (color != lastColor) {
    lastColor = color;
    neopixelWrite(PIN_LED, ((color >> 16) & 0xFF) / 6, ((color >> 8) & 0xFF) / 6, (color & 0xFF) / 6);
  }
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_CONTACTOR, OUTPUT);  digitalWrite(PIN_CONTACTOR, LOW);   // abierto al arrancar
  pinMode(PIN_LOCK, OUTPUT);       digitalWrite(PIN_LOCK, LOW);
  pinMode(PIN_BRUSH_EN, OUTPUT);   digitalWrite(PIN_BRUSH_EN, LOW);
  pinMode(PIN_BRUSH_R, OUTPUT);    digitalWrite(PIN_BRUSH_R, LOW);
  pinMode(PIN_BRUSH_L, OUTPUT);    digitalWrite(PIN_BRUSH_L, LOW);
  pinMode(PIN_BUZZER, OUTPUT);     digitalWrite(PIN_BUZZER, LOW);
  for (uint8_t i = 0; i < 4; i++) pinMode(PIN_BUMP[i], INPUT_PULLUP);
  pinMode(PIN_REED, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_BATT_ADC, ADC_11db);
  analogSetPinAttenuation(PIN_NTC_ADC, ADC_11db);

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  imuCalibrated = imuInit() && imuCalibrate();     // robot quieto y en piso plano
  imuOk = imuCalibrated;

  HoverSerial.begin(115200, SERIAL_8N1, PIN_HOVER_RX, PIN_HOVER_TX);
  SlaveSerial.begin(115200, SERIAL_8N1, PIN_SLAVE_RX, PIN_SLAVE_TX);
  SerialBT.begin("RobotEscolar");

  memset(&sens, 0, sizeof(sens));
  for (uint8_t i = 0; i < N_TOF; i++) sens.tof_mm[i] = TOF_ERROR;
  memset(&hoverFb, 0, sizeof(hoverFb));
  lastHoverMs = millis();

  digitalWrite(PIN_BUZZER, HIGH); delay(100); digitalWrite(PIN_BUZZER, LOW);   // chirrido de arranque

  // Cierra el contactor al final. Si tu placa tiene condensadores grandes, usa
  // resistencia de precarga en HARDWARE (ver README) para evitar la chispa.
  delay(500);
  bootDone = true;
  Serial.println(imuOk ? "Master listo" : "Master listo (IMU FALLA: no habra movimiento)");
}

void loop() {
  uint32_t now = millis();

  pollHover();
  pollSlave();
  pollPhone();

  if (now - tFast >= 10) {                // 100 Hz: sensado y fallas
    tFast = now;
    imuStep();
    bumpersStep();
    slowSensorsStep(now);
    evaluateFaults(now);
  }
  if (now - tCtl >= 20) {                 // 50 Hz: control
    tCtl = now;
    controlStep();
    brushStep(now);
    lockStep(now);
  }
  if (now - tTel >= 250) {                // 4 Hz: telemetria al celular
    tTel = now;
    telemetry();
  }
  if (now - tDbg >= 1000) {               // 1 Hz: depuracion por USB
    tDbg = now;
    Serial.printf("lat=%d live=%d tilt=%.1f bat=%.1fV front=%dcm tof=%dmm spd=%d brush=%d\n",
                  faultsLatched, faultsLive, tiltDeg, battV, (int)frontMinCm(), (int)tofMinMm(),
                  curSpeed, (int)brushOn);
  }

  outputsStep(now);
  delay(1);
}
