#include "mqtt_conn.hpp"
#include "../pswd/pswd.h"
#include "arm_config.hpp"      // servoCfg
#include "servo_control.hpp"   // MotionDone_t, motionDoneQueue, servos_getPositions
#include "power_monitor.hpp"   // power_takeLive
#include "speed_config.hpp"    // stepPeriodMs, configDirty, processConfig
#include "commands.hpp"        // processCommand
#include "wifi_conn.hpp"       // stMac

#include <WiFi.h>
#include <PubSubClient.h>

WiFiClient espClient;
PubSubClient client(espClient);

// MQTT
/*
const char* mqtt_server = "mqtt-dashboard.com"; // 192.168.1.50 //"192.168.0.226"
const int mqtt_port = 1883;
const char* mqtt_topic = "rob_arm/control"; // "stust/rob_arm/control" 
*/

const char* mqtt_server       = "mqtt-dashboard.com"; // mqtt-dashboard.com 
const int   mqtt_port         = 1883;
const char* mqtt_user         = MQTT_USER;
const char* mqtt_pass         = MQTT_PSWD;

// MQTT topics
const char* mqtt_topic              = "rob_arm/control";   // el brazo lee aquí
const char* mqtt_status_topic       = "rob_arm/status";    // el brazo escribe aquí
const char* mqtt_conn_topic         = "rob_arm/conexion";  // online/offline
const char* mqtt_config_topic       = "rob_arm/config";         // el brazo lee: velocidad
const char* mqtt_config_state_topic = "rob_arm/config/estado";  // configuración vigente (retenido)
const char* mqtt_current_topic      = "rob_arm/corriente";      // corriente en vivo (10 Hz)
const char* mqtt_energy_topic       = "rob_arm/energia";        // resumen por movimiento
const char* mqtt_degrees_topic      = "rob_arm/grados";         // pose en vivo (solo si cambia)

static const uint32_t LIVE_PUBLISH_MS    = 100;    // corriente y grados en vivo: 10 Hz
static const uint16_t MQTT_BUFFER_SIZE   = 512;    // el resumen de energía pasa de 256 bytes

// ---------------------------------------------------------------
// mqtt
// ---------------------------------------------------------------

/*
  Cadena para rob_arm/status:
    MOVEMENT_DONE gen=5 pos=base50,hombro90,codo60,muneca90,giro90,pinza90
  Devuelve false si no cupo en el buffer.
*/
static bool buildStatusMsg(char *out, size_t size, const MotionDone_t &ev) {
    int n = snprintf(out, size, "MOVEMENT_DONE gen=%lu pos=",
                     (unsigned long)ev.generation);

    for (int i = 0; i < NUM_SERVOS; i++) {
        if (n < 0 || (size_t)n >= size)
            return false;

        n += snprintf(out + n, size - n, "%s%s%d",
                      i ? "," : "", servoCfg[i].name, ev.pos[i]);
    }

    return n > 0 && (size_t)n < size;
}

// Escribe "base50,hombro90,..." (misma sintaxis que los comandos)
static bool buildPoseList(char *out, size_t size, const int pos[NUM_SERVOS]) {
    int n = 0;
    out[0] = '\0';
    for (int i = 0; i < NUM_SERVOS; i++) {
        n += snprintf(out + n, size - n, "%s%s%d", i ? "," : "", servoCfg[i].name, pos[i]);
        if (n < 0 || (size_t)n >= size)
            return false;
    }
    return true;
}

// Escribe {"base":90,...} con enteros
static bool buildJointJson(char *out, size_t size, const int *vi, const uint32_t *vu) {
    int n = snprintf(out, size, "{");
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (n < 0 || (size_t)n >= size)
            return false;
        long v = vi ? (long)vi[i] : (long)vu[i];
        n += snprintf(out + n, size - n, "%s\"%s\":%ld", i ? "," : "", servoCfg[i].name, v);
    }
    if (n < 0 || (size_t)n >= size)
        return false;
    n += snprintf(out + n, size - n, "}");
    return n > 0 && (size_t)n < size;
}

/*
  rob_arm/energia (un mensaje por movimiento):
  {"gen":7,"dur_ms":1450,"energia_J":3.214,"pico_mA":2875.4,"prom_mA":812.3,
   "vmin_V":5.62,"muestras":725,"saturadas":0,
   "ini":{"base":90,...},"fin":{"base":50,...},"per_ms":{"base":15,...}}
*/
static bool buildEnergyMsg(char *out, size_t size, const MotionDone_t &ev) {
    const PowerSummary_t &p = ev.power;
    char ini[96], fin[96], per[96];

    if (!buildJointJson(ini, sizeof(ini), p.startPos, NULL) ||
        !buildJointJson(fin, sizeof(fin), ev.pos, NULL) ||
        !buildJointJson(per, sizeof(per), NULL, p.period_ms))
        return false;

    int n = snprintf(out, size,
        "{\"gen\":%lu,\"dur_ms\":%lu,\"energia_J\":%.3f,\"pico_mA\":%.1f,\"prom_mA\":%.1f,"
        "\"vmin_V\":%.2f,\"muestras\":%lu,\"saturadas\":%lu,"
        "\"ini\":%s,\"fin\":%s,\"per_ms\":%s}",
        (unsigned long)ev.generation, (unsigned long)p.dur_ms, p.energy_J, p.peak_mA, p.avg_mA,
        p.vmin_V, (unsigned long)p.samples, (unsigned long)p.saturated,
        ini, fin, per);

    return n > 0 && (size_t)n < size;
}

/*
  rob_arm/config/estado (retenido): configuración de velocidad vigente.
  {"periodo_ms":{"base":15,...},"vel_grados_s":{"base":66.7,...},"rango_ms":[5,200]}
*/
static void publishConfig() {
    char per[128], vel[160], msg[352];
    int n;

    n = snprintf(per, sizeof(per), "{");
    for (int i = 0; i < NUM_SERVOS && n > 0 && (size_t)n < sizeof(per); i++)
        n += snprintf(per + n, sizeof(per) - n, "%s\"%s\":%lu",
                      i ? "," : "", servoCfg[i].name, (unsigned long)stepPeriodMs[i]);
    if (n > 0 && (size_t)n < sizeof(per))
        n += snprintf(per + n, sizeof(per) - n, "}");
    if (n <= 0 || (size_t)n >= sizeof(per)) {
        Serial.println("[MQTT] Config demasiado larga");
        return;
    }

    n = snprintf(vel, sizeof(vel), "{");
    for (int i = 0; i < NUM_SERVOS && n > 0 && (size_t)n < sizeof(vel); i++)
        n += snprintf(vel + n, sizeof(vel) - n, "%s\"%s\":%.1f",
                      i ? "," : "", servoCfg[i].name, 1000.0 / stepPeriodMs[i]);
    if (n > 0 && (size_t)n < sizeof(vel))
        n += snprintf(vel + n, sizeof(vel) - n, "}");
    if (n <= 0 || (size_t)n >= sizeof(vel)) {
        Serial.println("[MQTT] Config demasiado larga");
        return;
    }

    n = snprintf(msg, sizeof(msg),
                 "{\"periodo_ms\":%s,\"vel_grados_s\":%s,\"rango_ms\":[%lu,%lu]}",
                 per, vel, (unsigned long)MIN_PERIOD_MS, (unsigned long)MAX_PERIOD_MS);
    if (n <= 0 || (size_t)n >= sizeof(msg)) {
        Serial.println("[MQTT] Config demasiado larga");
        return;
    }

    if (client.publish(mqtt_config_state_topic, msg, true))
        Serial.printf("[MQTT] Config: %s\n", msg);
    else
        Serial.println("[MQTT] Error al publicar config");
}


void mqtt_init() {
    client.setServer(mqtt_server, mqtt_port);
    client.setCallback(mqttCallback);
    client.setKeepAlive(15);
    client.setSocketTimeout(3);

    if (!client.setBufferSize(MQTT_BUFFER_SIZE))
        Serial.println("[MQTT] No se pudo ampliar el buffer");

    // Stack ampliado: mensajes JSON con flotantes
    xTaskCreatePinnedToCore(TaskMQTT, "MQTT", 6144, NULL, 1, NULL, 1);
}

// Cada mensaje recibido se interpreta como un comando (ej. "base50")
void mqttCallback(char* topic, byte* payload, unsigned int length)
{
    char buf[100];

    if (length >= sizeof(buf))
        length = sizeof(buf) - 1;

    Serial.print("[MQTT] Recibido en ");
    Serial.print(topic);
    Serial.print(": ");

    for (unsigned int i = 0; i < length; i++) {
        Serial.print((char)payload[i]);
        buf[i] = (char)payload[i];
    }
    buf[length] = '\0';

    Serial.println();

    if (strcmp(topic, mqtt_config_topic) == 0)
        processConfig(buf);
    else
        processCommand(buf);
}

void TaskMQTT(void *pvParameters)
{
    unsigned long lastAttempt = 0;
    unsigned long lastLive    = 0;                // corriente y grados en vivo
    int  lastPose[NUM_SERVOS];
    bool havePose = false;                        // false: publicar la pose aunque no cambie

    String clientId = "RobArm-" + stMac;

    while (1) {
        if (WiFi.status() == WL_CONNECTED) {

            if (!client.connected()) {
                if (millis() - lastAttempt >= 5000) {
                    lastAttempt = millis();

                    Serial.print("[MQTT] Conectando con ID: ");
                    Serial.println(clientId);

                    //if (client.connect(clientId.c_str())) {
                    if (client.connect(clientId.c_str(), mqtt_user, mqtt_pass,
                    mqtt_conn_topic, 0, true, "offline")) 
                    {   
                        Serial.println("[MQTT] Conectado");
                        client.publish(mqtt_conn_topic, "online", true);         // retenido

                        if (client.subscribe(mqtt_topic)) {
                            Serial.print("[MQTT] Suscrito a: ");
                            Serial.println(mqtt_topic);
                        }

                        if (client.subscribe(mqtt_config_topic)) {
                            Serial.print("[MQTT] Suscrito a: ");
                            Serial.println(mqtt_config_topic);
                        }

                        configDirty = true;   // publicar la configuración vigente
                        havePose    = false;  // y la pose actual
                    } else {
                        Serial.printf(
                            "[MQTT] Error de conexion: %d\n",
                            client.state()
                        );
                    }
                }
            } else {
                client.loop();

                MotionDone_t ev;
                if (xQueueReceive(motionDoneQueue, &ev, 0) == pdTRUE) {
                    char msg[128];

                    if (!buildStatusMsg(msg, sizeof(msg), ev))
                        Serial.println("[MQTT] Status demasiado largo");
                    else if (client.publish(mqtt_status_topic, msg, true))   // retenido
                        Serial.printf("[MQTT] Publicado: %s\n", msg);
                    else
                        Serial.println("[MQTT] Error al publicar MOVEMENT_DONE");

                    // Rama energia: resumen eléctrico del movimiento (evento, no retenido)
                    if (ev.power.valid) {
                        char emsg[448];
                        if (!buildEnergyMsg(emsg, sizeof(emsg), ev))
                            Serial.println("[MQTT] Energia demasiado largo");
                        else if (client.publish(mqtt_energy_topic, emsg))
                            Serial.printf("[MQTT] Energia: %s\n", emsg);
                        else
                            Serial.println("[MQTT] Error al publicar energia");
                    }
                }

                // Ramas en vivo: corriente (10 Hz) y grados (solo si cambian)
                if (millis() - lastLive >= LIVE_PUBLISH_MS) {
                    lastLive = millis();

                    float avgMa, peakMa, avgV;
                    if (power_takeLive(&avgMa, &peakMa, &avgV)) {
                        char cmsg[80];
                        snprintf(cmsg, sizeof(cmsg), "{\"mA\":%.1f,\"pico_mA\":%.1f,\"V\":%.2f}",
                                 avgMa, peakMa, avgV);
                        client.publish(mqtt_current_topic, cmsg);
                    }

                    int pose[NUM_SERVOS];
                    servos_getPositions(pose);

                    bool changed = !havePose;
                    for (int i = 0; i < NUM_SERVOS && !changed; i++)
                        changed = (pose[i] != lastPose[i]);

                    if (changed) {
                        char gmsg[96];
                        if (buildPoseList(gmsg, sizeof(gmsg), pose))
                            client.publish(mqtt_degrees_topic, gmsg);
                        memcpy(lastPose, pose, sizeof(lastPose));
                        havePose = true;
                    }
                }

                // Rama config/estado: tras un cambio de velocidad o al conectar
                if (configDirty) {
                    configDirty = false;
                    publishConfig();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
