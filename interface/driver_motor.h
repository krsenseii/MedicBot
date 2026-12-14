#ifndef DRIVER_MOTORES_H
#define DRIVER_MOTORES_H

// Inicialización de los motores
void motores_init(void);

// Detener ambos motores
void detener(void);

// Movimiento por distancia
void mover_adelante(float distancia_cm);
void mover_atras(float distancia_cm);

// Rotación por ángulo
// Positivo = derecha | Negativo = izquierda
void rotar(float grados);

#endif // DRIVER_MOTORES_H