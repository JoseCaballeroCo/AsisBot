/*
  robot_protocol.h
  Paquetes binarios y receptor con checksum, compartido por:
    - master_esp32           (ESP32 principal)
    - slave_sensores_esp32   (ESP32 de sensores)
  Este archivo debe ser IDENTICO en las dos carpetas.

  Regla de checksum (la misma que usa el firmware del hoverboard):
  XOR de todas las palabras de 16 bits del paquete, excepto la ultima.
*/
#pragma once
#include <Arduino.h>
#include <string.h>

// ---------------------------------------------------------------
// Paquete ESCLAVO DE SENSORES -> MASTER  (UART, 115200 baud, ~30 Hz)
// ---------------------------------------------------------------
#define SENSOR_START_FRAME 0xBEEF
#define N_US   6        // ultrasonidos HC-SR04
#define N_TOF  4        // ToF VL53L1X (zona de la boca)
#define US_NO_ECHO 400  // sin eco = nada en 4 m (libre)
#define US_ERROR   0xFFFF   // sensor desconectado o fallando
#define TOF_ERROR  0xFFFF   // sensor ToF sin datos o fallando

// Indices de ultrasonidos: 0 frente-centro, 1 frente-izq, 2 frente-der,
//                          3 atras, 4 lateral-izq, 5 lateral-der
typedef struct __attribute__((packed)) {
  uint16_t start;           // SENSOR_START_FRAME
  uint16_t us_cm[N_US];     // 2..400 cm, US_NO_ECHO o US_ERROR
  uint16_t tof_mm[N_TOF];   // mm, 4000 = libre, TOF_ERROR = fallo
  uint16_t seq;             // contador de paquetes
  uint16_t checksum;
} SensorPacket;

// ---------------------------------------------------------------
// Protocolo de la placa del hoverboard (firmware hoverboard-firmware-hack-FOC,
// ejemplo hoverserial). 115200 baud, 8N1.
// ---------------------------------------------------------------
#define HOVER_START_FRAME 0xABCD

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  steer;     // -1000..1000
  int16_t  speed;     // -1000..1000
  uint16_t checksum;
} HoverCmd;

typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  cmd1;
  int16_t  cmd2;
  int16_t  speedR_meas;
  int16_t  speedL_meas;
  int16_t  batVoltage;   // centesimas de voltio (verificar en tu version)
  int16_t  boardTemp;    // decimas de grado (verificar en tu version)
  uint16_t cmdLed;
  uint16_t checksum;
} HoverFeedback;

// ---------------------------------------------------------------
// Utilidades
// ---------------------------------------------------------------
template <typename T>
uint16_t frameChecksum(const T &p) {
  static_assert(sizeof(T) % 2 == 0, "El paquete debe tener tamano par");
  const uint8_t *b = reinterpret_cast<const uint8_t *>(&p);
  uint16_t x = 0;
  for (size_t i = 0; i + 2 < sizeof(T); i += 2) {   // todas menos la ultima
    uint16_t w;
    memcpy(&w, b + i, 2);
    x ^= w;
  }
  return x;
}

// Receptor byte a byte: busca el marcador de inicio, junta el paquete y
// valida el checksum. Devuelve true solo cuando llega un paquete valido.
template <typename T>
class FrameRx {
 public:
  explicit FrameRx(uint16_t startFrame) : _start(startFrame), _n(0) {}

  bool feed(uint8_t b, T &out) {
    if (_n == 0) {
      if (b == (_start & 0xFF)) _buf[_n++] = b;
      return false;
    }
    if (_n == 1) {
      if (b == (_start >> 8)) {
        _buf[_n++] = b;
      } else {
        _n = 0;
        if (b == (_start & 0xFF)) _buf[_n++] = b;
      }
      return false;
    }
    _buf[_n++] = b;
    if (_n < sizeof(T)) return false;
    T tmp;
    memcpy(&tmp, _buf, sizeof(T));
    uint16_t cs;
    memcpy(&cs, _buf + sizeof(T) - 2, 2);
    if (frameChecksum(tmp) != cs) {   // falso inicio o ruido: busca otro inicio dentro del buffer
      resync();
      return false;
    }
    _n = 0;
    out = tmp;
    return true;
  }

 private:
  void resync() {
    for (size_t j = 1; j + 1 < sizeof(T); j++) {
      if (_buf[j] == (_start & 0xFF) && _buf[j + 1] == (_start >> 8)) {
        size_t keep = sizeof(T) - j;
        memmove(_buf, _buf + j, keep);
        _n = keep;
        return;
      }
    }
    _n = 0;
    if (_buf[sizeof(T) - 1] == (_start & 0xFF)) { _buf[0] = _buf[sizeof(T) - 1]; _n = 1; }
  }

  uint16_t _start;
  size_t   _n;
  uint8_t  _buf[sizeof(T)];
};
