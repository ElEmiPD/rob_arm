#include "wifi_conn.hpp"
#include "../pswd/pswd.h"

#include <WiFi.h>

String stMac;

// Credenciales (pswd.h)
const char* ssid = MY_WIFI_SSID;
const char* password = MY_WIFI_PSWD;

// ---------------------------------------------------------------
// wifi
// ---------------------------------------------------------------
void wifi_init() {
    WiFi.mode(WIFI_STA);
    stMac = WiFi.macAddress();

    Serial.print("[WiFi] MAC: ");
    Serial.println(stMac);

    xTaskCreatePinnedToCore(TaskWIFI, "WiFi", 3072, NULL, 2, NULL, 0);
}

void TaskWIFI(void *pvParameters)
{
    const uint32_t WIFI_TIMEOUT_MS = 15000;

    while (1) {
        if (WiFi.status() != WL_CONNECTED) {
            Serial.println("[WiFi] Conectando...");
            WiFi.disconnect();
            WiFi.begin(ssid, password);

            uint32_t t0 = millis();
            while (WiFi.status() != WL_CONNECTED &&
                   millis() - t0 < WIFI_TIMEOUT_MS) {
                vTaskDelay(pdMS_TO_TICKS(500));
            }

            if (WiFi.status() == WL_CONNECTED) {
                Serial.print("[WiFi] Conectado. IP: ");
                Serial.println(WiFi.localIP());
            } else {
                Serial.println("[WiFi] Timeout, reintentando en 5 s");
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
