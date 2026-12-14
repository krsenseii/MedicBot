# MedicBot - ESP-NOW + apertura de compuertas (ESP-IDF 5.5)

Proyecto para dos ESP32 independientes: uno en el robot MedicBot y otro en la estanteria. La comunicacion se realiza mediante ESP-NOW, sin router.

Esta version integra tres salidas MCPWM para servos en el ESP32 de la estanteria. Cuando la estanteria recibe `MSG_DISPENSE_REQ`, abre el servo correspondiente al numero de compartimento.

## 1. Pines y servos

Asignacion inicial:

| Compartimento | GPIO de señal |
|---|---:|
| 1 | GPIO18 |
| 2 | GPIO19 |
| 3 | GPIO21 |

Los servos se configuran a 50 Hz. En `main/servo_control.c` puedes ajustar:

- `SERVO_MIN_PULSE_US` y `SERVO_MAX_PULSE_US` si tu servo necesita otros pulsos.
- `SERVO_CLOSED_ANGLE` y `SERVO_OPEN_ANGLE` para calibrar las posiciones mecanicas.
- Los GPIO de `s_servos[]` si el cableado cambia.

**Alimentacion:** alimenta los servos desde una fuente externa adecuada a la tension y corriente de sus modelos. No los alimentes desde un GPIO ni desde el pin 3V3 del ESP32. Une el GND de la fuente de servos con el GND del ESP32. La señal PWM del ESP32 va al cable de señal del servo.

## 2. Seleccionar el firmware de cada placa

En `main/main.c`, cambia esta linea antes de compilar cada ESP32:

Para el robot:

```c
#define APP_ROLE APP_ROLE_ROBOT
```

Para la estanteria:

```c
#define APP_ROLE APP_ROLE_SHELF
```

Compila y flashea cada placa por separado. Ambas deben usar el mismo canal ESP-NOW (canal 1 en `espnow_link.h`).

## 3. Prueba automatica de apertura

Por defecto, el firmware del robot envia una unica solicitud de prueba al arrancar, al compartimento 1:

```c
#define SEND_TEST_REQUEST_ON_BOOT 1
#define TEST_COMPARTMENT 1
```

Para probar otro servo, cambia `TEST_COMPARTMENT` a 2 o 3. Despues, cuando integres la navegacion real, cambia `SEND_TEST_REQUEST_ON_BOOT` a `0` y envia la solicitud desde la logica que decida que caja recoger:

```c
medicbot_espnow_send(MSG_DISPENSE_REQ, numero_compartimento, 0);
```

## 4. Secuencia de mensajes

1. El robot envia `HELLO` por broadcast para descubrir la estanteria.
2. La estanteria responde `HELLO_ACK` y ambas placas aprenden la MAC de la otra.
3. El robot envia `MSG_DISPENSE_REQ` con `compartment = 1`, `2` o `3`.
4. La estanteria mueve el servo correspondiente y responde `MSG_ACK` y `MSG_DOOR_OPEN`.
5. Cuando el robot detecta con el HX711 que ha recibido el paquete, debe enviar `MSG_PICKUP_OK` con el mismo numero de compartimento.
6. La estanteria cierra el servo y envia `MSG_CLOSE_DONE`.
7. Si no recibe `MSG_PICKUP_OK` en 10 segundos, cierra por seguridad y envia `MSG_PICKUP_TIMEOUT`.

Solo se permite una compuerta abierta a la vez. Una solicitud para otro compartimento mientras hay una compuerta abierta responde con `MSG_ERROR`. Una solicitud repetida para el mismo compartimento no vuelve a accionar el servo ni reinicia el timeout.

## 5. Compilar

En la consola de ESP-IDF 5.5:

```bash
idf.py set-target esp32
idf.py build
idf.py -p COM5 flash monitor
```

Sustituye `COM5` por el puerto serie de la placa. El componente MCPWM se declara como dependencia `esp_driver_mcpwm` en `main/CMakeLists.txt`.

## 6. Importante sobre las pruebas

El código integra la orden ESP-NOW con el movimiento del servo, pero no se ha compilado ni ejecutado en una placa física en este entorno. Hay que compilarlo con tu instalación de ESP-IDF 5.5 y comprobar primero el recorrido del servo sin carga, ajustando los ángulos para que no fuerce el mecanismo. El código de HX711 todavía no está integrado: el robot debe enviar `MSG_PICKUP_OK` cuando su lectura de peso confirme una recogida estable.
