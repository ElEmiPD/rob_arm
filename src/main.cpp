// Version 2: control de servos por puerto serial (semaforo + tareas FreeRTOS)
#include <Arduino.h>
#include "power_monitor.hpp"
#include "servo_control.hpp"
#include "wifi_conn.hpp"
#include "mqtt_conn.hpp"

void setup() {
    Serial.begin(115200);

    power_init();       
    initServos(); 
    wifi_init();
    mqtt_init();
}

void loop() {
    vTaskDelete(NULL);   // todo corre en tareas FreeRTOS; loopTask ya no es necesaria
}