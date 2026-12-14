#include "power_monitor.hpp"
#include "speed_config.hpp"   // stepPeriodMs (velocidad al iniciar el movimiento)

#include <Wire.h>
#include <Adafruit_INA219.h>

// Medición de corriente
static const int      INA_SDA_PIN        = 21;
static const int      INA_SCL_PIN        = 22;
static const uint32_t POWER_SAMPLE_MS    = 2;      // 500 muestras/s
static const float    SHUNT_LIMIT_MV     = 319.0f; // el INA219 satura en ±320 mV de shunt

// ---------------------------------------------------------------
// Sensor de corriente INA219
// ---------------------------------------------------------------
static Adafruit_INA219 ina219;              // dirección I2C 0x40
static bool powerOk = false;                // true si el INA219 respondió al arrancar

static portMUX_TYPE powerMux = portMUX_INITIALIZER_UNLOCKED;

// Acumuladores del movimiento en curso (los protege powerMux)
static bool     pwActive    = false;
static uint32_t pwStartMs   = 0;
static double   pwEnergyJ   = 0.0;
static double   pwSumMa     = 0.0;
static float    pwPeakMa    = 0.0f;
static float    pwVminV     = 0.0f;
static uint32_t pwSamples   = 0;
static uint32_t pwSaturated = 0;
static int      pwStartPos[NUM_SERVOS];
static uint32_t pwPeriodMs[NUM_SERVOS];

// Ventana de la corriente en vivo (los protege powerMux)
static double   lvSumMa  = 0.0;
static double   lvSumV   = 0.0;
static float    lvPeakMa = 0.0f;
static uint32_t lvCount  = 0;

// Suma una muestra a la ventana en vivo y, si hay movimiento, al resumen
static void powerAccumulate(float mA, float busV, float shuntMv, float dtS) {
    portENTER_CRITICAL(&powerMux);

    lvSumMa += mA;
    lvSumV  += busV;
    if (lvCount == 0 || mA > lvPeakMa) lvPeakMa = mA;
    lvCount++;

    if (pwActive) {
        pwEnergyJ += (double)busV * (mA / 1000.0) * dtS;   // E = V·I·dt
        pwSumMa   += mA;
        if (pwSamples == 0 || mA > pwPeakMa)  pwPeakMa = mA;
        if (pwSamples == 0 || busV < pwVminV) pwVminV  = busV;
        if (fabsf(shuntMv) >= SHUNT_LIMIT_MV) pwSaturated++;
        pwSamples++;
    }

    portEXIT_CRITICAL(&powerMux);
}

// Muestrea el INA219 cada POWER_SAMPLE_MS
static void TaskPower(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    uint32_t   tPrev = micros();

    while (1) {
        float shuntMv = ina219.getShuntVoltage_mV();
        float busV    = ina219.getBusVoltage_V();     // voltaje en los servos (lado de la carga)
        float mA      = ina219.getCurrent_mA();

        uint32_t now = micros();
        float dtS = (now - tPrev) * 1e-6f;
        tPrev = now;

        powerAccumulate(mA, busV, shuntMv, dtS);

        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(POWER_SAMPLE_MS));
    }
}

// Inicia el resumen de un movimiento (lo llama processCommand cuando el brazo estaba en reposo)
void power_beginMovement(const int startPos[NUM_SERVOS]) {
    portENTER_CRITICAL(&powerMux);

    if (!pwActive) {                 // si ya hay uno abierto, el comando nuevo se suma a él
        pwActive    = true;
        pwStartMs   = millis();
        pwEnergyJ   = 0.0;
        pwSumMa     = 0.0;
        pwPeakMa    = 0.0f;
        pwVminV     = 0.0f;
        pwSamples   = 0;
        pwSaturated = 0;
        for (int i = 0; i < NUM_SERVOS; i++) {
            pwStartPos[i] = startPos[i];
            pwPeriodMs[i] = stepPeriodMs[i];
        }
    }

    portEXIT_CRITICAL(&powerMux);
}

// Cierra el movimiento y entrega su resumen (lo llama TaskMotionMonitor)
void power_endMovement(PowerSummary_t *out) {
    portENTER_CRITICAL(&powerMux);

    out->valid     = powerOk && pwActive && pwSamples > 0;
    out->dur_ms    = millis() - pwStartMs;
    out->energy_J  = (float)pwEnergyJ;
    out->peak_mA   = pwPeakMa;
    out->avg_mA    = pwSamples ? (float)(pwSumMa / pwSamples) : 0.0f;
    out->vmin_V    = pwVminV;
    out->samples   = pwSamples;
    out->saturated = pwSaturated;
    for (int i = 0; i < NUM_SERVOS; i++) {
        out->startPos[i]  = pwStartPos[i];
        out->period_ms[i] = pwPeriodMs[i];
    }
    pwActive = false;

    portEXIT_CRITICAL(&powerMux);
}

// Promedio y pico desde la última llamada (lo llama TaskMQTT cada LIVE_PUBLISH_MS)
bool power_takeLive(float *avgMa, float *peakMa, float *avgV) {
    bool ok;

    portENTER_CRITICAL(&powerMux);

    ok = powerOk && lvCount > 0;
    if (ok) {
        *avgMa  = (float)(lvSumMa / lvCount);
        *avgV   = (float)(lvSumV / lvCount);
        *peakMa = lvPeakMa;
    }
    lvSumMa = 0.0; lvSumV = 0.0; lvPeakMa = 0.0f; lvCount = 0;

    portEXIT_CRITICAL(&powerMux);
    return ok;
}

void power_init() {
    Wire.begin(INA_SDA_PIN, INA_SCL_PIN);

    if (!ina219.begin(&Wire)) {
        Serial.println("[Power] INA219 no encontrado: el brazo funciona sin medicion");
        return;
    }

    Wire.setClock(400000);           // I2C rápido: 3 lecturas por muestra
    powerOk = true;                  // calibración por defecto: 32 V, hasta 3.2 A con shunt de 0.1 ohm

    xTaskCreatePinnedToCore(TaskPower, "Power", 3072, NULL, 2, NULL, 1);
    Serial.println("[Power] INA219 listo");
}
