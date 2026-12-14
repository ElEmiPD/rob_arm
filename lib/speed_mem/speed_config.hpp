#ifndef SPEED_CONFIG_HPP
#define SPEED_CONFIG_HPP

#include <Arduino.h>
#include "arm_config.hpp"

// Rango de velocidad: milisegundos por grado
static const uint32_t DEFAULT_PERIOD_MS = 15;
static const uint32_t MIN_PERIOD_MS     = 5;     // ~200 °/s
static const uint32_t MAX_PERIOD_MS     = 200;   // 5 °/s

// Periodo de cada tarea de servo (ms por grado). Lo escribe processConfig.
extern volatile uint32_t stepPeriodMs[NUM_SERVOS];

// TaskMQTT debe (re)publicar rob_arm/config/estado
extern volatile bool configDirty;

// Carga los periodos guardados en NVS (o el valor por defecto en el primer arranque)
void loadPeriods();

// Interpreta un mensaje de configuración: "base20,codo30", "todos15", "estado"
void processConfig(char *cmd);

#endif // SPEED_CONFIG_HPP
