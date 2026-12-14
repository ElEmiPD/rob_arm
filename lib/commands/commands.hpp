#ifndef COMMANDS_HPP
#define COMMANDS_HPP

#include <Arduino.h>

// Mutex para evitar condiciones de carrera entre comandos (Serial y MQTT)
extern SemaphoreHandle_t commandMutex;

// Interpreta un comando de movimiento como "base50" o "codo 60"
void processCommand(char *cmd);

// Tarea que lee los comandos del puerto serial (ej. "base50", "codo60")
void TaskSerial(void *pvParameters);

#endif // COMMANDS_HPP
