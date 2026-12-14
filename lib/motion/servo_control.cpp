#include "servo_control.hpp"
#include "power_monitor.hpp"   // power_endMovement
#include "speed_config.hpp"    // stepPeriodMs, loadPeriods
#include "commands.hpp"        // commandMutex, TaskSerial

#include <ESP32Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;
Servo servo5;
Servo servo6;

// Feedback de movimiento
SemaphoreHandle_t motionDoneSemaphore;

// Cola de longitud 1 (xQueueOverwrite): solo importa el movimiento más reciente
QueueHandle_t     motionDoneQueue;

static portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint8_t pendingServos = 0;
static volatile uint32_t motionGeneration = 0;
static volatile uint32_t completedGeneration = 0;

static const TickType_t SETTLE_TICKS = pdMS_TO_TICKS(300);

/*
  Posición a la que debe llegar cada servo.
  La escriben TaskSerial y mqttCallback, y la lee la tarea de cada servo
  (enteros de 32 bits: acceso atómico en ESP32).
*/
static volatile int targetPos[NUM_SERVOS];
static volatile int currentPos[NUM_SERVOS];

// Avanza 1 grado hacia el objetivo (solo escribe si hay cambio)
static inline bool stepServo(Servo &servo, int idx, int &pos) {
    int target = targetPos[idx];

    if (pos == target)
        return false;

    pos += (pos < target) ? 1 : -1;
    servo.write(pos);
    currentPos[idx] = pos;
    return true;
}

// ---------------------------------------------------------------
// Acceso a la pose desde otros módulos (protegido por motionMux)
// ---------------------------------------------------------------

void servos_getTargets(int out[NUM_SERVOS]) {
    portENTER_CRITICAL(&motionMux);
    for (int i = 0; i < NUM_SERVOS; i++)
        out[i] = targetPos[i];
    portEXIT_CRITICAL(&motionMux);
}

void servos_getPositions(int out[NUM_SERVOS]) {
    portENTER_CRITICAL(&motionMux);
    for (int i = 0; i < NUM_SERVOS; i++)
        out[i] = currentPos[i];
    portEXIT_CRITICAL(&motionMux);
}

bool servos_setTargets(const int newTargets[NUM_SERVOS], int startPos[NUM_SERVOS]) {
    bool wasIdle;

    portENTER_CRITICAL(&motionMux);

    wasIdle = (pendingServos == 0);          // el brazo estaba en reposo
    for (int i = 0; i < NUM_SERVOS; i++)
        startPos[i] = currentPos[i];

    for (int i = 0; i < NUM_SERVOS; i++)
        targetPos[i] = newTargets[i];

    pendingServos = NUM_SERVOS;
    motionGeneration++;

    portEXIT_CRITICAL(&motionMux);

    return wasIdle;
}

void TaskMotionMonitor(void *pvParameters) {

    uint32_t lastReportedGeneration = 0;

    while (1) {

        if (xSemaphoreTake(motionDoneSemaphore, portMAX_DELAY) == pdTRUE) {

            bool completed = false;
            MotionDone_t ev;

            portENTER_CRITICAL(&motionMux);

            if (pendingServos == 0 &&
                completedGeneration != lastReportedGeneration) {

                ev.generation = completedGeneration;
                for (int i = 0; i < NUM_SERVOS; i++)
                    ev.pos[i] = currentPos[i];        // foto de la posición final

                lastReportedGeneration = ev.generation;
                completed = true;
            }

            portEXIT_CRITICAL(&motionMux);

            if (completed) {
                power_endMovement(&ev.power);        // energía y picos de este movimiento

                Serial.printf(
                    "[ARM] MOVEMENT_DONE - Generation: %lu\n",
                    (unsigned long)ev.generation
                );
                // Sobrescribe: si hay uno previo sin publicar, gana el más reciente
                xQueueOverwrite(motionDoneQueue, &ev);
            }
        }
    }
}

// ---------------------------------------------------------------
// Servos
// ---------------------------------------------------------------

void initServos() {

    // 1) Sincronización
    motionDoneSemaphore = xSemaphoreCreateBinary();
    commandMutex        = xSemaphoreCreateMutex();
        motionDoneQueue     = xQueueCreate(1, sizeof(MotionDone_t));   // ver cambio 4

    if (motionDoneSemaphore == NULL || commandMutex == NULL || motionDoneQueue == NULL) {
        Serial.println("[ARM] Error creando mecanismos de sincronizacion");
        while (1) vTaskDelay(pdMS_TO_TICKS(1000));   // no continuar sin sincronización
    }

    // 2) Estado inicial
    for (int i = 0; i < NUM_SERVOS; i++) {
        targetPos[i]  = POS_INICIAL;
        currentPos[i] = POS_INICIAL;                 // ver cambio 5
    }

    loadPeriods();          // velocidad guardada en NVS (15 ms/grado si no hay)

    // 3) Pines
    servo1.attach(pinSM1);
    servo2.attach(pinSM2);
    servo3.attach(pinSM3);
    servo4.attach(pinSM4);
    servo5.attach(pinSM5);
    servo6.attach(pinSM6);

    // 4) Supervisor antes que los servos
    xTaskCreate(TaskMotionMonitor, "MotionMonitor", 2048, NULL, 2, NULL);

    // 5) Servos (arranque escalonado para no saturar la fuente)
    xTaskCreate(TaskServo1, "TaskServo1", 2048, NULL, 1, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));
    xTaskCreate(TaskServo2, "TaskServo2", 2048, NULL, 1, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));
    xTaskCreate(TaskServo3, "TaskServo3", 2048, NULL, 1, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));
    xTaskCreate(TaskServo4, "TaskServo4", 2048, NULL, 1, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));
    xTaskCreate(TaskServo5, "TaskServo5", 2048, NULL, 1, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));
    xTaskCreate(TaskServo6, "TaskServo6", 2048, NULL, 1, NULL);

    // 6) Entrada de comandos AL FINAL
    xTaskCreate(TaskSerial, "TaskSerial", 3072, NULL, 1, NULL);

    Serial.println("[Servos] Comandos: <nombre><angulo>, ej. base50, codo60");
    Serial.println("[Servos] Velocidad: cfg <nombre><ms>, ej. cfg base20 | cfg todos15 | cfg estado");

    for (int i = 0; i < NUM_SERVOS; i++) {
        Serial.printf("  %s (%d a %d)\n", servoCfg[i].name, servoCfg[i].minAngle, servoCfg[i].maxAngle);
    }
}

void checkServoCompletion(int idx, int pos, TickType_t lastMoveTick,
                          uint32_t &lastGeneration, bool &reported)
{
    bool allCompleted = false;

    // Fuera de la sección crítica
    bool settled = (xTaskGetTickCount() - lastMoveTick) >= SETTLE_TICKS;

    portENTER_CRITICAL(&motionMux);

    uint32_t generation = motionGeneration;

    if (generation != lastGeneration) {
        lastGeneration = generation;
        reported = false;
    }

    if (!reported &&
        settled &&
        pos == targetPos[idx] &&
        pendingServos > 0) {

        pendingServos--;
        reported = true;

        if (pendingServos == 0) {
            completedGeneration = generation;
            allCompleted = true;
        }
    }

    portEXIT_CRITICAL(&motionMux);

    if (allCompleted) {
        xSemaphoreGive(motionDoneSemaphore);
    }
}

// Tareas de los servos

void TaskServo1(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo1 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;


    // Base
    servo1.write(posServo1);

    while (1) {
        if (stepServo(servo1, 0, posServo1))
        lastMoveTick = xTaskGetTickCount();

        checkServoCompletion(0, posServo1, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[0]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo2(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo2 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;

    servo2.write(posServo2);

    while (1) {
        
        if (stepServo(servo2, 1, posServo2))
            lastMoveTick = xTaskGetTickCount();
        checkServoCompletion(1, posServo2, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[1]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo3(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo3 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;
    servo3.write(posServo3);

    while (1) {
        if (stepServo(servo3, 2, posServo3))
            lastMoveTick = xTaskGetTickCount();
        checkServoCompletion(2, posServo3, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[2]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo4(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo4 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;
    servo4.write(posServo4);

    while (1) {
            
        if (stepServo(servo4, 3, posServo4))
            lastMoveTick = xTaskGetTickCount();
        checkServoCompletion(3, posServo4, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[3]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo5(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo5 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;
    servo5.write(posServo5);

    while (1) {

        if (stepServo(servo5, 4, posServo5))
            lastMoveTick = xTaskGetTickCount();
        checkServoCompletion(4, posServo5, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[4]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo6(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo6 = POS_INICIAL;

    uint32_t lastGeneration = 0;
    bool reported = false;
    TickType_t lastMoveTick = 0;
    servo6.write(posServo6);

    while (1) {
        if (stepServo(servo6, 5, posServo6))
            lastMoveTick = xTaskGetTickCount();
        checkServoCompletion(5, posServo6, lastMoveTick, lastGeneration, reported);
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(stepPeriodMs[5]));
        //vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}
