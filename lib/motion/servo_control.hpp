#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>
#include "arm_config.hpp"
#include "power_monitor.hpp"   // PowerSummary_t

// Evento de fin de movimiento: TaskMotionMonitor -> TaskMQTT
typedef struct {
    uint32_t       generation;
    int            pos[NUM_SERVOS];   // posición final de cada servo (grados)
    PowerSummary_t power;             // energía y corriente del movimiento
} MotionDone_t;

// Cola de longitud 1 (xQueueOverwrite): solo importa el movimiento más reciente
extern QueueHandle_t motionDoneQueue;

// Función principal para inicializar los servos y lanzar las tareas de FreeRTOS
void initServos();

// Copia los objetivos actuales de los 6 servos
void servos_getTargets(int out[NUM_SERVOS]);

// Copia la posición actual de los 6 servos
void servos_getPositions(int out[NUM_SERVOS]);

/*
  Aplica nuevos objetivos e inicia una nueva generación de movimiento.
  Escribe en startPos la pose de partida.
  Devuelve true si el brazo estaba en reposo.
*/
bool servos_setTargets(const int newTargets[NUM_SERVOS], int startPos[NUM_SERVOS]);

// Declaración de las tareas
void TaskServo1(void *pvParameters);
void TaskServo2(void *pvParameters);
void TaskServo3(void *pvParameters);
void TaskServo4(void *pvParameters);
void TaskServo5(void *pvParameters);
void TaskServo6(void *pvParameters);

#endif // SERVO_CONTROL_H
