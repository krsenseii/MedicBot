#ifndef DRIVER_MOTORES_H
#define DRIVER_MOTORES_H

// Inicialización de los motores
void motores_init(void);

// Control de velocidad no bloqueante: valores entre -255 y 255.
// Positivo = avance, negativo = retroceso.
void motores_set_velocidad(int velocidad_izq, int velocidad_der);

// Movimiento por distancia
////void mover_adelante(float distancia_cm);
////void mover_atras(float distancia_cm);
////void detener(void);

// Rotación por ángulo
// Positivo = derecha | Negativo = izquierda
////void rotar(float grados);

#endif // DRIVER_MOTORES_H
