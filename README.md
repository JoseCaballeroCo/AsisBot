# Robot escolar: firmware de los controladores

## Roles

| Controlador | Rol | Qué hace | Habla con |
|---|---|---|---|
| ESP32 principal (`master_esp32`) | **MASTER** | Decide todo: seguridad, límites, cepillo, cajón | Los 3 de abajo |
| ESP32 de sensores (`slave_sensores_esp32`) | **ESCLAVO 1** | Solo mide ultrasonidos y ToF y reporta | Master (UART) |
| Placa del hoverboard | **ESCLAVO 2** | Solo mueve los motores y reporta velocidad y batería | Master (UART) |
| Celular Android | **Cliente** | Voz, pantalla, conversación y órdenes de alto nivel | Master (Bluetooth SPP) |

El celular propone y el master decide. Si el celular, el esclavo de sensores o la placa dejan de responder, el master detiene el robot.

## Sensores por controlador

**ESP32 principal:** 1 IMU MPU6050, 4 bumpers (microinterruptores NC), 1 reed switch (cajón), 1 divisor de tensión de batería, 1 NTC 10 kΩ. Actuadores: contactor DC, cerradura, driver BTS7960 del cepillo, buzzer y LED WS2812.

**ESP32 de sensores:** 6 ultrasonidos HC-SR04 y 4 ToF VL53L1X.

**Placa del hoverboard:** sensores Hall de los motores (ya incluidos).

## Cableado ESP32 principal

| Función | GPIO | Notas |
|---|---|---|
| UART hoverboard RX / TX | 16 / 17 | Cruzado: TX del ESP32 al RX de la placa |
| UART con esclavo de sensores RX / TX | 26 / 27 | Cruzado con GPIO17 / GPIO16 del esclavo |
| I2C SDA / SCL (MPU6050) | 21 / 22 | |
| Bumpers frente 0 y 1 | 13, 14 | NC a GND, con pull-up interno |
| Bumpers atrás 2 y 3 | 23, 25 | Cable roto = bumper presionado (a prueba de fallos) |
| Reed del cajón | 33 | Cerrado = LOW |
| Contactor DC | 4 | Vía MOSFET o módulo relé. HIGH = potencia a motores |
| Cerradura | 5 | Vía MOSFET con diodo 1N4007 |
| BTS7960: R_EN + L_EN unidos | 32 | |
| BTS7960: RPWM / LPWM | 18 / 19 | LPWM siempre LOW |
| Buzzer | 2 | Activo, vía transistor |
| LED WS2812 | 15 | |
| Voltaje de batería | 35 | Divisor 100 kΩ / 6,8 kΩ (máx. 42 V da 2,7 V) |
| Temperatura de batería | 34 | 3V3, 10 kΩ, nodo (ADC), NTC 10 kΩ, GND |

## Cableado ESP32 de sensores

| Sensor | TRIG | ECHO | Disparo |
|---|---|---|---|
| US0 frente-centro | 4 | 34 | Grupo A |
| US3 atrás | 19 | 39 | Grupo A |
| US1 frente-izq | 5 | 35 | Grupo B |
| US5 lateral-der | 25 | 33 | Grupo B |
| US2 frente-der | 18 | 36 | Grupo C |
| US4 lateral-izq | 23 | 32 | Grupo C |

- Cada ECHO lleva divisor de 1 kΩ y 2 kΩ (el HC-SR04 saca 5 V y el ESP32 aguanta 3,3 V), o usa HC-SR04P de 3,3 V.
- ToF VL53L1X: SDA 21, SCL 22 compartidos. XSHUT de cada uno: 13, 14, 27 y 26 (de izquierda a derecha de la boca).
- UART al master: TX = 17, RX = 16.
- LED de vida: GPIO2 (parpadea al enviar paquetes).

## Alimentación (importante)

- Los ESP32, el celular y los sensores se alimentan desde la batería **antes del contactor**, con su propio fusible y DC-DC.
- El contactor corta **solo** la potencia hacia la placa del hoverboard. Así el master sigue vivo para avisar y recuperarse.
- El paro de emergencia físico va en serie con la bobina del contactor, por hardware. No depende de ningún código.
- El contactor debe ser de **corriente continua**. Si tu placa tiene condensadores grandes, usa una resistencia de precarga o una salida de arranque suave para evitar la chispa al cerrar.
- Todos los GND van unidos (estrella desde el negativo de la batería).

## Instalación

1. Arduino IDE con el soporte de placas **esp32 by Espressif** (2.0.x o 3.x). Placa: `ESP32 Dev Module`.
2. Para el esclavo de sensores, instala la librería **VL53L1X (Pololu)** desde el gestor de librerías.
3. Cada carpeta lleva su `robot_protocol.h`. Debe ser **idéntico** en las dos.
4. Flashea cada ESP32 por separado.

## Protocolo celular a master (texto, una línea terminada en `\n`)

| Comando | Efecto |
|---|---|
| `PING` | Heartbeat. Envíalo cada 200 ms. Sin datos por 500 ms el robot se detiene |
| `DRV,<vel>,<giro>` | Valores de -1000 a 1000 (por mil del máximo). Positivo = adelante y giro a la derecha |
| `BRUSH,1` / `BRUSH,0` | Pide encender o apagar el cepillo. Solo gira con la boca despejada |
| `LOCK,1` | Abre el cajón 5 s, solo con el robot detenido |
| `STOP` | Detiene y apaga el cepillo |
| `RESET` | Limpia las fallas latcheadas si la causa ya pasó |

El master responde cuatro veces por segundo:

```
TEL,latch,live,bat_V,bat_C,tilt,frontCm,backCm,tofMinMm,brush,doorClosed,lockOpen
```

Bits de falla: `1` inclinación, `2` batería caliente o NTC, `4` batería baja, `8` sin celular, `16` sin esclavo de sensores, `32` sin hoverboard, `64` IMU.

Para probar sin escribir una app: instala **Serial Bluetooth Terminal** en Android, empareja `RobotEscolar` y envía los comandos a mano.

## Orden de pruebas

1. **Ruedas en el aire**, sin cepillo conectado. Enciende el robot en piso plano y quieto (la IMU se calibra al arrancar).
2. Mira el monitor serie del master (115200): debe mostrar `tilt` cerca de 0 y valores de batería coherentes.
3. Mira el monitor serie del esclavo: debe decir `ToF activos: 1 1 1 1`.
4. Mueve la mano delante de cada ultrasonido y cada ToF, y comprueba qué índice cambia en la telemetría.
5. Envía `DRV,200,0` con `PING` periódico. Si adelante va hacia atrás, cambia `INVERT_SPEED`.
6. Inclina el robot con cuidado: a unos 15° debe parar y marcar falla. `RESET` solo funciona con el robot de nuevo plano.
7. Corta el Bluetooth: en 500 ms el robot debe frenar.
8. Desconecta un ultrasonido: la falla debe bloquear el movimiento hacia ese lado.
9. Ruedas en el suelo, a baja velocidad. Calibra `SPEED_TRAVEL_MAX` con cinta métrica y cronómetro hasta 0,8 m/s.
10. Solo al final conecta el cepillo, con un adulto presente y la zona libre.

## Limitaciones conocidas

- **No se ha probado en hardware.** La lógica del protocolo sí se probó en un PC (incluyendo 20.000 paquetes con ruido), pero el resto del código no se pudo compilar ni ejecutar aquí. Espera ajustar pines, signos y constantes.
- La IMU asume que el robot arranca en piso plano. Si enciendes sobre una rampa, el "cero" quedará mal.
- Los ToF reportan "libre" cuando no ven objetivo. Superficies muy oscuras o de vidrio pueden engañarlos. Pruébalos con un maniquí del tamaño de un niño antes de confiar en la zona de la boca.
- El cepillo se enciende y apaga sin rampa de PWM. Añade arranque suave si el pico de corriente molesta.
- El paro de emergencia, el contactor y los fusibles son hardware y no se pueden sustituir por software.
