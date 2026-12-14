#ifndef MQTT_CONN_HPP
#define MQTT_CONN_HPP

#include <Arduino.h>

void mqtt_init();
void TaskMQTT(void *pvParameters);
void mqttCallback(char* topic, byte* payload, unsigned int length);

#endif // MQTT_CONN_HPP
