#ifndef WIFI_CONN_HPP
#define WIFI_CONN_HPP

#include <Arduino.h>

// MAC de la estación (la usa TaskMQTT para el client ID)
extern String stMac;

void wifi_init();
void TaskWIFI(void *pvParameters);

#endif // WIFI_CONN_HPP
