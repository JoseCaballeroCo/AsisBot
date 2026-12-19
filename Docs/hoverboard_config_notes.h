/*
  ============================================================
  PLACA DEL HOVERBOARD  (ESCLAVO 2: solo mueve los motores)
  ============================================================
  No se escribe codigo nuevo: se carga el firmware abierto
      https://github.com/EFeru/hoverboard-firmware-hack-FOC
  y se configura para recibir ordenes por UART desde el ESP32 master.

  IMPORTANTE: los nombres exactos de las opciones pueden cambiar entre versiones
  del firmware. Revisa su wiki y el ejemplo "hoverserial" de tu version.

  PASOS
  1) Identifica tu placa (GD32/STM32F103, "2.x" o "1.x") y su pinout en la wiki del proyecto.
  2) Conecta un ST-Link a los pines SWD de la placa: GND, SWCLK, SWDIO y 3V3.
     (La placa viene con proteccion de lectura: al flashear se borra el firmware original.
      No hay vuelta atras facil, asi que prueba primero con la placa ya comprada para esto.)
  3) Compila con el entorno VARIANT_USART (PlatformIO) y flashea.
  4) Calibra motores y sensores Hall con el modo de calibracion del firmware, ruedas EN EL AIRE.

  OPCIONES A REVISAR EN Inc/config.h
*/

// Control por UART (en lugar de ADC/PPM/nunchuk):
//   #define VARIANT_USART
//
// Usa UNA de las dos UART de los cables de sensores (cable izquierdo = USART2,
// derecho = USART3) para control y feedback, y quita la depuracion de esa misma UART:
//   #define CONTROL_SERIAL_USART2 ...
//   #define FEEDBACK_SERIAL_USART2
//   Baudrate: 115200, 8N1  (debe coincidir con HoverSerial.begin(115200) del master)
//
// Timeout propio del firmware (SERIAL_TIMEOUT): si no llegan comandos validos, la
// placa detiene los motores por si sola. Es una segunda barrera ademas del watchdog del master.
// El master envia un comando cada 20 ms.
//
// Limites recomendados para un robot cerca de ninos (el master ya limita, esto es respaldo):
//   - Corriente de fase maxima reducida (I_MOT_MAX) segun tus motores
//   - Voltaje minimo de bateria (BAT_LVL ...) alineado con 10S: ~3.2 V por celda
//   - Sin modo turbo, sin "modo deportivo"

/*
  CABLEADO ENTRE ESP32 MASTER Y PLACA HOVERBOARD (cable de sensor de 6 hilos)
      ESP32 GPIO17 (TX2)  ->  RX de la placa
      ESP32 GPIO16 (RX2)  <-  TX de la placa
      ESP32 GND           --  GND de la placa
  NO conectes el hilo de 5 V del cable de sensor al ESP32 (la placa lo entrega como salida).
  Los niveles logicos son de 3.3 V: compatible con el ESP32 sin adaptador.
  Verifica cual hilo es TX y cual RX con un multimetro y la wiki antes de conectar.

  ENCENDIDO
  La placa se enciende con su pulsador y se "auto-sujeta". Si el contactor corta su
  alimentacion, al volver la energia NO arrancara sola. Hay que puentear el pulsador
  (con la ayuda de un MOSFET o un rele pequeno) para que arranque cuando le llegue energia.
  Depende del modelo de placa: confirmalo en la wiki.
*/
