#include "speed_config.hpp"
#include "commands.hpp"   // commandMutex

#include <Preferences.h>

/*
  Velocidad: milisegundos que tarda cada servo en avanzar 1 grado
  (periodo de su tarea). La escribe processConfig y la lee cada tarea
  de servo en cada ciclo: el cambio aplica en el siguiente paso,
  incluso a mitad de un movimiento.
    15 ms/grado -> ~66 °/s (valor original)
*/

volatile uint32_t stepPeriodMs[NUM_SERVOS];

// TaskMQTT debe (re)publicar rob_arm/config/estado
volatile bool configDirty = false;

static Preferences prefs;

// ---------------------------------------------------------------
// Configuración de velocidad
// ---------------------------------------------------------------

typedef enum {
    TOK_EMPTY,   // token vacío (ej. ",,")
    TOK_WORD,    // solo letras: "estado"
    TOK_PAIR,    // nombre + número: "base20", "codo 30"
    TOK_ERROR    // formato inválido (el mensaje ya se imprimió)
} TokenType_t;

/*
  Limpia el token (quita espacios, pasa a minúsculas) en 'clean'.
  Si es TOK_PAIR, deja solo el nombre en 'clean' y el número en 'value'.
*/
static TokenType_t parseToken(const char *token, char *clean, size_t size,
                              long &value, const char *tag) {
    size_t n = 0;

    for (const char *p = token; *p && n < size - 1; p++) {
        if (!isspace((unsigned char)*p))
            clean[n++] = (char)tolower((unsigned char)*p);
    }
    clean[n] = '\0';

    if (n == 0)
        return TOK_EMPTY;

    char *num = clean;
    while (*num && !isdigit((unsigned char)*num) && *num != '-')
        num++;

    if (*num == '\0')
        return TOK_WORD;

    if (num == clean) {
        Serial.printf("%s Formato invalido: %s\n", tag, clean);
        return TOK_ERROR;
    }

    char *end;
    value = strtol(num, &end, 10);

    if (*end != '\0') {
        Serial.printf("%s Valor invalido: %s\n", tag, clean);
        return TOK_ERROR;
    }

    *num = '\0';
    return TOK_PAIR;
}

// Índice del servo con ese nombre, o -1
static int findServo(const char *name) {
    for (int i = 0; i < NUM_SERVOS; i++)
        if (strcmp(name, servoCfg[i].name) == 0)
            return i;
    return -1;
}

// Clave NVS por servo, ej. "per_hombro" (máx. 15 caracteres)
static void periodKey(char *key, size_t size, int idx) {
    snprintf(key, size, "per_%s", servoCfg[idx].name);
}

// Carga los periodos guardados (o el valor por defecto en el primer arranque)
void loadPeriods() {
    for (int i = 0; i < NUM_SERVOS; i++)
        stepPeriodMs[i] = DEFAULT_PERIOD_MS;

    if (!prefs.begin("rob_arm", true))      // solo lectura; falla si aún no existe
        return;

    for (int i = 0; i < NUM_SERVOS; i++) {
        char key[16];
        periodKey(key, sizeof(key), i);

        uint32_t v = prefs.getUInt(key, DEFAULT_PERIOD_MS);
        if (v >= MIN_PERIOD_MS && v <= MAX_PERIOD_MS)
            stepPeriodMs[i] = v;
    }

    prefs.end();
}

static void savePeriods() {
    if (!prefs.begin("rob_arm", false)) {
        Serial.println("[Config] No se pudo abrir NVS");
        return;
    }

    for (int i = 0; i < NUM_SERVOS; i++) {
        char key[16];
        periodKey(key, sizeof(key), i);
        prefs.putUInt(key, stepPeriodMs[i]);
    }

    prefs.end();
}

/*
  Mensajes en rob_arm/config (o por Serial con el prefijo "cfg "):
    base20,codo30   -> ms por grado de esos servos
    todos15         -> mismo periodo para los seis
    estado          -> solo republica la configuración vigente
  Rango válido: MIN_PERIOD_MS a MAX_PERIOD_MS. El cambio aplica de inmediato,
  incluso a mitad de un movimiento, y se guarda en NVS.
*/
void processConfig(char *cmd) {

    xSemaphoreTake(commandMutex, portMAX_DELAY);

    uint32_t newPeriods[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++)
        newPeriods[i] = stepPeriodMs[i];

    bool changed = false;

    char *saveptr = NULL;
    char *token = strtok_r(cmd, ",", &saveptr);

    for (; token != NULL; token = strtok_r(NULL, ",", &saveptr)) {

        char clean[50];
        long ms = 0;
        TokenType_t type = parseToken(token, clean, sizeof(clean), ms, "[Config]");

        if (type == TOK_EMPTY || type == TOK_ERROR)
            continue;

        if (type == TOK_WORD) {
            if (strcmp(clean, "estado") != 0)
                Serial.printf("[Config] Formato invalido: %s\n", clean);
            continue;                       // "estado": solo republicar
        }

        if (ms < (long)MIN_PERIOD_MS || ms > (long)MAX_PERIOD_MS) {
            Serial.printf("[Config] %s: periodo fuera de rango (%lu a %lu ms)\n",
                          clean, (unsigned long)MIN_PERIOD_MS, (unsigned long)MAX_PERIOD_MS);
            continue;
        }

        if (strcmp(clean, "todos") == 0) {
            for (int i = 0; i < NUM_SERVOS; i++)
                newPeriods[i] = (uint32_t)ms;
            changed = true;
            Serial.printf("[Config] todos -> %ld ms/grado\n", ms);
            continue;
        }

        int i = findServo(clean);

        if (i < 0) {
            Serial.printf("[Config] Servo desconocido: %s\n", clean);
            continue;
        }

        newPeriods[i] = (uint32_t)ms;
        changed = true;
        Serial.printf("[Config] %s -> %ld ms/grado\n", servoCfg[i].name, ms);
    }

    if (changed) {
        for (int i = 0; i < NUM_SERVOS; i++)
            stepPeriodMs[i] = newPeriods[i];   // 32 bits: escritura atómica

        savePeriods();
    }

    configDirty = true;     // TaskMQTT publica el resultado (cambió o no)

    xSemaphoreGive(commandMutex);
}
