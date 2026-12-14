#ifndef POWER_MONITOR_HPP
#define POWER_MONITOR_HPP

#include <Arduino.h>
#include "arm_config.hpp"

// Resumen eléctrico de un movimiento (desde que el brazo sale del reposo hasta MOVEMENT_DONE)
typedef struct {
    bool     valid;                   // false si el INA219 no está o no hubo medición
    uint32_t dur_ms;                  // duración, incluye los 300 ms de asentamiento
    float    energy_J;                // energía entregada a los servos
    float    peak_mA;                 // corriente máxima (muestras de ~1 ms)
    float    avg_mA;                  // corriente promedio
    float    vmin_V;                  // voltaje mínimo en los servos (caída de la fuente)
    uint32_t samples;                 // muestras usadas
    uint32_t saturated;               // muestras con el shunt en su límite (pico real mayor)
    int      startPos[NUM_SERVOS];    // pose al iniciar
    uint32_t period_ms[NUM_SERVOS];   // velocidad al iniciar (ms por grado)
} PowerSummary_t;

// Sensor de corriente INA219: inicializa el I2C y crea TaskPower
void power_init();

// Inicia el resumen de un movimiento (lo llama processCommand cuando el brazo estaba en reposo)
void power_beginMovement(const int startPos[NUM_SERVOS]);

// Cierra el movimiento y entrega su resumen (lo llama TaskMotionMonitor)
void power_endMovement(PowerSummary_t *out);

// Promedio y pico desde la última llamada (lo llama TaskMQTT cada LIVE_PUBLISH_MS)
bool power_takeLive(float *avgMa, float *peakMa, float *avgV);

#endif // POWER_MONITOR_HPP
