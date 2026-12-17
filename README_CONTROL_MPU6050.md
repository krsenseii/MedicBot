# Control de avance con MPU6050

Este proyecto conserva los componentes y las tareas de ESP-IDF originales. El control de avance usa los dos motores DC sin encoder, mantiene el rumbo de arranque con la velocidad angular Z de la MPU6050 y se detiene ante un obstáculo frontal a 25 cm.

## Qué hace

- Muestrea el ultrasónico y la IMU en una tarea periódica y ajusta la velocidad de cada rueda cada 20 ms.
- Empieza a avanzar automáticamente cuando la primera lectura válida confirma que el camino está libre.
- Si una medición válida indica 25 cm o menos, para los motores. Reanuda cuando obtiene tres lecturas nuevas por encima de 30 cm.
- Si deja de recibir datos válidos de la IMU o del ultrasónico, mantiene los motores parados.
- Si no llega eco porque no hay un objeto dentro de los 5 m de alcance configurados, lo interpreta como camino libre; un fallo del ping sí detiene el robot.
- Conserva las funciones `controller_retorno()` y `controller_peticion()`; ambas usan el mismo control de rumbo.
- Mantiene la tarea Wi-Fi separada para que esperar a la red no impida el control local.

## Cableado que usa el firmware

| Elemento | GPIO |
| --- | ---: |
| MPU6050 SDA | 18 |
| MPU6050 SCL | 19 |
| Ultrasónico TRIGGER | 5 |
| Ultrasónico ECHO | 23 |
| Infrarrojo digital | 4 |
| Motor izquierdo IN1 / IN2 | 25 / 33 |
| Motor derecho IN3 / IN4 | 26 / 27 |

El ECHO del HC-SR04 debe entregar como máximo 3,3 V al ESP32; usa un divisor de tensión si el módulo entrega 5 V. El cable ECHO se ha movido a GPIO23 para no compartir GPIO18 con SDA.

## Puesta en marcha y ajuste

Al encender, deja el robot quieto mientras calibra el giroscopio (unos 10 segundos). El rumbo que tenga al terminar la calibración se toma como rumbo recto. Para que eso corresponda con el pasillo, coloca el robot alineado antes de arrancar.

Los valores iniciales están al principio de `components/controller/motor_controller.c`:

- `VELOCIDAD_BASE_PWM`: velocidad de avance (0–255).
- `GANANCIA_RUMBO_P`: fuerza de corrección según el error de rumbo.
- `GANANCIA_GIRO_D`: amortiguación según la velocidad de giro.
- `CORRECCION_MAX_PWM`: límite del ajuste diferencial de las ruedas.

Empieza con el robot elevado para comprobar el sentido de corrección. Si al desviarse aumenta el giro en vez de reducirse, invierte el signo de `correccion_pwm` en el controlador o revisa la orientación y el cableado de los motores.

## Límite de la corrección lateral

La MPU6050 no mide la posición lateral del robot. Con el hardware actual, que solo declara un ultrasónico frontal y un infrarrojo digital, este firmware corrige el rumbo para reducir las desviaciones causadas por la diferencia de velocidad entre motores. No puede saber si el robot ya está desplazado hacia una pared ni recentrarlo respecto al pasillo. Integrar la aceleración para calcular esa posición acumularía demasiado error.

Para corregir la posición Y respecto al pasillo hace falta una referencia lateral: por ejemplo, un sensor de distancia mirando a una pared para mantener una separación fija, o sensores a ambos lados para centrar el robot. Esa medida se puede incorporar al controlador sin encoders.
