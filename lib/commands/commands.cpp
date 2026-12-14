#include "commands.hpp"
#include "arm_config.hpp"      // servoCfg
#include "servo_control.hpp"   // servos_getTargets, servos_getPositions, servos_setTargets
#include "power_monitor.hpp"   // power_beginMovement
#include "speed_config.hpp"    // processConfig

#include <strings.h>           // strncasecmp

//Mutex para evitar condiciones de carrera
SemaphoreHandle_t commandMutex;

// Interpreta un comando como "base50" o "codo 60"

void processCommand(char *cmd) {

    if (commandMutex != NULL)
        xSemaphoreTake(commandMutex, portMAX_DELAY);

    int newTargets[NUM_SERVOS];

    servos_getTargets(newTargets);

    bool validCommand = false;

    char *saveptr = NULL;
    char *token = strtok_r(cmd, ",", &saveptr);

    while (token != NULL) {

        char clean[50];
        size_t n = 0;

        for (char *p = token; *p && n < sizeof(clean) - 1; p++) {
            if (!isspace((unsigned char)*p))
                clean[n++] = (char)tolower((unsigned char)*p);
        }

        clean[n] = '\0';

        if (n == 0) {
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        if (strcmp(clean, "paro") == 0) {
            servos_getPositions(newTargets);        // congelar donde están

            validCommand = true;
            Serial.println("[Command] PARO DE EMERGENCIA");
            break;                                  // ignora el resto de tokens
        }

        char *num = clean;

        while (*num && !isdigit((unsigned char)*num) && *num != '-')
            num++;

        if (*num == '\0' || num == clean) {
            Serial.printf("[Command] Formato invalido: %s\n", clean);
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        char *end;
        long angle = strtol(num, &end, 10);

        if (*end != '\0') {
            Serial.printf("[Command] Angulo invalido: %s\n", clean);
            token = strtok_r(NULL, ",", &saveptr);
            continue;
        }

        *num = '\0';

        bool found = false;

        for (int i = 0; i < NUM_SERVOS; i++) {

            if (strcmp(clean, servoCfg[i].name) == 0) {

                found = true;

                if (angle < servoCfg[i].minAngle ||
                    angle > servoCfg[i].maxAngle) {

                    Serial.printf(
                        "[Command] %s fuera de rango (%d a %d)\n",
                        servoCfg[i].name,
                        servoCfg[i].minAngle,
                        servoCfg[i].maxAngle
                    );

                } else {

                    newTargets[i] = (int)angle;
                    validCommand = true;

                    Serial.printf(
                        "[Command] %s -> %ld\n",
                        servoCfg[i].name,
                        angle
                    );
                }

                break;
            }
        }

        if (!found)
            Serial.printf("[Command] Servo desconocido: %s\n", clean);

        token = strtok_r(NULL, ",", &saveptr);
    }

    if (validCommand) {

        int  startPos[NUM_SERVOS];
        bool wasIdle = servos_setTargets(newTargets, startPos);   // true: el brazo estaba en reposo

        if (wasIdle)
            power_beginMovement(startPos);       // fuera de motionMux: no se anidan spinlocks

        Serial.println("[ARM] Nuevo movimiento iniciado");
    }

    if (commandMutex != NULL)
        xSemaphoreGive(commandMutex);
}

// ---------------------------------------------------------------

// Tarea que acumula caracteres hasta recibir fin de línea
void TaskSerial(void *pvParameters) {
    char buf[100];
    size_t len = 0;
    bool overflow = false;                 

    while (1) {
        while (Serial.available()) {
            char c = (char)Serial.read();

            if (c == '\n' || c == '\r') {
                if (overflow) {
                    Serial.println("\n[Serial] Linea demasiado larga, descartada");
                    overflow = false;
                    len = 0;
                } else if (len > 0) {
                    buf[len] = '\0';

                    // "cfg base20,codo30" -> configuración; lo demás -> movimiento
                    if (strncasecmp(buf, "cfg ", 4) == 0)
                        processConfig(buf + 4);
                    else
                        processCommand(buf);

                    len = 0;
                }
            } else if (len < sizeof(buf) - 1) {
                buf[len++] = c;
                Serial.write(c);  // echo
            } else {
                overflow = true;           
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
