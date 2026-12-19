/*
  ============================================================
  ROBOT ESCOLAR - ESP32 DE SENSORES  (ESCLAVO)
  ============================================================
  Solo mide y reporta. No toma decisiones: el MASTER decide.
  Si este ESP32 se cuelga, el master deja de recibir paquetes
  y detiene el robot.

  SENSORES QUE USA ESTE CONTROLADOR
    - 6 ultrasonidos HC-SR04  (en 3 grupos que se disparan a la vez)
        0 frente-centro | 1 frente-izq | 2 frente-der
        3 atras         | 4 lateral-izq | 5 lateral-der
    - 4 ToF VL53L1X (I2C, direcciones reasignadas con XSHUT)
        zona de la boca de limpieza, de izquierda a derecha

  ENLACE CON EL MASTER
    UART2: TX = GPIO17 -> RX del master (GPIO26)
           RX = GPIO16 <- TX del master (GPIO27)   (reservado, hoy no se usa)
    Comparten GND.

  LIBRERIA: "VL53L1X" de Pololu (Gestor de librerias de Arduino).
  PLACA: "ESP32 Dev Module". Core Arduino-ESP32 2.0.x o 3.x.
  ============================================================
*/

#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include "robot_protocol.h"

// ======================= PINES =======================
//                         0   1   2   3   4   5
const uint8_t US_TRIG[N_US] = { 4,  5, 18, 19, 23, 25};
const uint8_t US_ECHO[N_US] = {34, 35, 36, 39, 32, 33};   // solo entrada; ECHO con divisor 1k/2k a 3.3 V
// Grupos que se miden a la vez (sensores lejanos entre si, sin interferencia)
const uint8_t US_PAIRS[3][2] = { {0, 3}, {1, 5}, {2, 4} };

const uint8_t TOF_XSHUT[N_TOF] = {13, 14, 27, 26};
#define PIN_SDA        21
#define PIN_SCL        22
#define PIN_MASTER_RX  16
#define PIN_MASTER_TX  17
#define PIN_LED_ALIVE   2

#define US_TIMEOUT_US  25000UL    // ~4.3 m
#define TOF_STALE_MS   300

HardwareSerial &MasterSerial = Serial2;
VL53L1X tof[N_TOF];

uint16_t usCm[N_US];
uint16_t tofMm[N_TOF];
uint32_t tofLastMs[N_TOF];
bool     tofOk[N_TOF];
uint16_t seq = 0;

// ======================= ULTRASONIDOS =======================
// Dispara dos sensores a la vez y mide los dos ecos sin bloquear con pulseIn.
// Un HC-SR04 sano SIEMPRE sube el pin Echo (aunque no haya obstaculo):
//   sube y baja   -> distancia valida
//   sube y no baja -> nada en 4 m (libre)
//   nunca sube    -> sensor desconectado o dañado (US_ERROR)
void measurePair(uint8_t a, uint8_t b) {
  const uint8_t id[2] = {a, b};
  uint32_t rise[2] = {0, 0}, fall[2] = {0, 0};

  digitalWrite(US_TRIG[a], LOW);  digitalWrite(US_TRIG[b], LOW);
  delayMicroseconds(4);
  digitalWrite(US_TRIG[a], HIGH); digitalWrite(US_TRIG[b], HIGH);
  delayMicroseconds(10);
  digitalWrite(US_TRIG[a], LOW);  digitalWrite(US_TRIG[b], LOW);

  uint32_t t0 = micros();
  while ((uint32_t)(micros() - t0) < US_TIMEOUT_US) {
    uint32_t t = micros();
    for (uint8_t k = 0; k < 2; k++) {
      bool hi = digitalRead(US_ECHO[id[k]]);
      if (hi && rise[k] == 0) rise[k] = t;
      else if (!hi && rise[k] != 0 && fall[k] == 0) fall[k] = t;
    }
    if (fall[0] && fall[1]) break;
  }

  for (uint8_t k = 0; k < 2; k++) {
    uint16_t cm;
    if (rise[k] == 0 || (uint32_t)(rise[k] - t0) < 100) {
      cm = US_ERROR;                                   // nunca subio, o estaba pegado en alto
    } else if (fall[k] == 0) {
      cm = US_NO_ECHO;                                 // libre
    } else {
      uint32_t dur = fall[k] - rise[k];                // microsegundos
      uint32_t d = dur / 58;                           // cm
      cm = (uint16_t)constrain((int)d, 2, US_NO_ECHO);
    }
    usCm[id[k]] = cm;
  }
  delay(8);                                            // deja morir los ecos antes del siguiente grupo
}

// ======================= ToF VL53L1X =======================
void tofInit() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);

  for (uint8_t i = 0; i < N_TOF; i++) {                // todos apagados
    pinMode(TOF_XSHUT[i], OUTPUT);
    digitalWrite(TOF_XSHUT[i], LOW);
  }
  delay(10);

  for (uint8_t i = 0; i < N_TOF; i++) {                // se enciende uno a la vez y se le da su direccion
    digitalWrite(TOF_XSHUT[i], HIGH);
    delay(10);
    tof[i].setTimeout(200);
    if (!tof[i].init()) {
      tofOk[i] = false;
      digitalWrite(TOF_XSHUT[i], LOW);                 // lo apaga para que no choque en 0x29
      continue;
    }
    tof[i].setAddress(0x30 + i);
    tof[i].setDistanceMode(VL53L1X::Short);            // inmune a luz ambiente, hasta ~1.3 m
    tof[i].setMeasurementTimingBudget(33000);
    tof[i].startContinuous(40);
    tofOk[i] = true;
  }
}

void tofUpdate() {
  uint32_t now = millis();
  for (uint8_t i = 0; i < N_TOF; i++) {
    if (!tofOk[i]) continue;
    if (!tof[i].dataReady()) continue;
    tof[i].read(false);
    switch (tof[i].ranging_data.range_status) {
      case VL53L1X::RangeValid:
        tofMm[i] = tof[i].ranging_data.range_mm;  break;
      case VL53L1X::RangeValidMinRangeClipped:
      case VL53L1X::MinRangeFail:
        tofMm[i] = 0;                             break;   // objeto pegado al sensor
      case VL53L1X::HardwareFail:
        tofMm[i] = TOF_ERROR;                     break;
      default:
        tofMm[i] = 4000;                          break;   // sin objetivo en rango: libre
    }
    tofLastMs[i] = now;
  }
}

// ======================= ENVIO AL MASTER =======================
void sendPacket() {
  SensorPacket p;
  p.start = SENSOR_START_FRAME;
  for (uint8_t i = 0; i < N_US; i++) p.us_cm[i] = usCm[i];
  uint32_t now = millis();
  for (uint8_t i = 0; i < N_TOF; i++)
    p.tof_mm[i] = (tofOk[i] && (now - tofLastMs[i]) < TOF_STALE_MS) ? tofMm[i] : TOF_ERROR;
  p.seq = seq++;
  p.checksum = frameChecksum(p);
  MasterSerial.write((const uint8_t *)&p, sizeof(p));
}

// ======================= SETUP / LOOP =======================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED_ALIVE, OUTPUT);

  for (uint8_t i = 0; i < N_US; i++) {
    pinMode(US_TRIG[i], OUTPUT);
    digitalWrite(US_TRIG[i], LOW);
    pinMode(US_ECHO[i], INPUT);
    usCm[i] = US_ERROR;
  }
  for (uint8_t i = 0; i < N_TOF; i++) { tofMm[i] = TOF_ERROR; tofLastMs[i] = 0; tofOk[i] = false; }

  tofInit();
  MasterSerial.begin(115200, SERIAL_8N1, PIN_MASTER_RX, PIN_MASTER_TX);

  Serial.print("ToF activos: ");
  for (uint8_t i = 0; i < N_TOF; i++) Serial.print(tofOk[i] ? "1 " : "0 ");
  Serial.println();
}

void loop() {
  static uint8_t pair = 0;

  measurePair(US_PAIRS[pair][0], US_PAIRS[pair][1]);
  tofUpdate();
  sendPacket();                                        // ~30 paquetes por segundo

  pair = (pair + 1) % 3;
  digitalWrite(PIN_LED_ALIVE, (seq & 0x08) ? HIGH : LOW);   // parpadea = vivo
}
