#include "servo_control.hpp"

#if VERSION == 2
#include <WiFi.h>
#include <PubSubClient.h>
#endif

Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;
Servo servo5;
Servo servo6;

// Handles de las tareas
/*
TaskHandle_t taskServo1Handle = NULL;
TaskHandle_t taskServo2Handle = NULL;
TaskHandle_t taskServo3Handle = NULL;
TaskHandle_t taskServo4Handle = NULL;
TaskHandle_t taskServo5Handle = NULL;
TaskHandle_t taskServo6Handle = NULL;
*/


// Feedback de movimiento
SemaphoreHandle_t motionDoneSemaphore;

// Resumen eléctrico de un movimiento (desde que el brazo sale del reposo hasta MOVEMENT_DONE)
typedef struct {
    bool     valid;                   // false si el INA219 no está o no hubo medición
    uint32_t dur_ms;                  // duración, incluye los 300 ms de asentamiento
    float    energy_J;                // energía entregada a los servos
    float    peak_mA;                 // corriente máxima (muestras de ~1 ms)
    float    avg_mA;                  // corriente promedio
    float    vmin_V;                  // voltaje mínimo en los servos (caída de la fuente)
    uint32_t samples;                 // muestras usadas
    uint32_t saturated;               // muestras con el shunt en su límite (pico real mayor)
    int      startPos[NUM_SERVOS];    // pose al iniciar
    uint32_t period_ms[NUM_SERVOS];   // velocidad al iniciar (ms por grado)
} PowerSummary_t;

// Evento de fin de movimiento: TaskMotionMonitor -> TaskMQTT
typedef struct {
    uint32_t       generation;
    int            pos[NUM_SERVOS];   // posición final de cada servo (grados)
    PowerSummary_t power;             // energía y corriente del movimiento
    bool           pc;                // true si fue un comando del PC (lleva ACK)
    bool           pcSeguro;          // modo aplicado: true = "seguro"
    uint32_t       pcSeq;             // seq del comando del PC
} MotionDone_t;

// Cola de longitud 1 (xQueueOverwrite): solo importa el movimiento más reciente
QueueHandle_t     motionDoneQueue;

static portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;

static volatile uint8_t pendingServos = 0;
static volatile uint32_t motionGeneration = 0;
static volatile uint32_t completedGeneration = 0;

//Mutex para evitar condiciones de carrera
SemaphoreHandle_t commandMutex;

// wifi y mqtt
String stMac;

WiFiClient espClient;
PubSubClient client(espClient);

/*
  Nombre del comando y rango de cada servo (indice 0 = servo 1).
  Comando: <nombre><angulo>  ->  base50, codo60, pinza120 ...
  Cambia los nombres aquí si tu brazo usa otros.
*/
struct ServoConfig {
    const char *name;
    int minAngle;
    int maxAngle;
};

static const ServoConfig servoCfg[NUM_SERVOS] = {
    {"base",   0,   180},  // Servo 1
    {"hombro", 20,  150},  // Servo 2
    {"codo",   0,   180},  // Servo 3
    {"muneca", 10,  180},  // Servo 4
    {"giro",   0,   180},  // Servo 5
    {"pinza",  20,  150}   // Servo 6
};

static const int POS_INICIAL = 90;
static const TickType_t SETTLE_TICKS = pdMS_TO_TICKS(300);

//-----------------------------------------------------
// Red configurable SIN recompilar (se guarda en NVS; por Serial: ver netCmd)
// Valores por defecto: lib/pswd/pswd.h (y los macros de abajo)
#ifndef DEF_BROKER
#define DEF_BROKER "broker.hivemq.com"
#endif
#ifndef DEF_PORT
#define DEF_PORT 1883
#endif
#define PC_PREFIJO "robarm/brazo01"   // por defecto; se cambia con: prefijo <texto>

static char g_ssid[33]   = MY_WIFI_SSID;
static char g_pass[65]   = MY_WIFI_PSWD;
static char g_host[64]   = DEF_BROKER;
static int  g_port       = DEF_PORT;
static char g_muser[32]  = MQTT_USER;
static char g_mpass[32]  = MQTT_PSWD;
static char g_prefix[48] = PC_PREFIJO;
static char g_cmd[64], g_ack[64], g_tel[64];

const char* ssid        = g_ssid;
const char* password    = g_pass;
const char* mqtt_server = g_host;
const char* mqtt_user   = g_muser;
const char* mqtt_pass   = g_mpass;
const char* pc_cmd_topic = g_cmd;   // el brazo lee: {"seq","destino","modo"}
const char* pc_ack_topic = g_ack;   // el brazo escribe: resultado de cada seq
const char* pc_tel_topic = g_tel;   // el brazo escribe: {"mA","V"} en vivo
#define mqtt_port g_port

static void netBuildTopics() {
    snprintf(g_cmd, sizeof g_cmd, "%s/cmd", g_prefix);
    snprintf(g_ack, sizeof g_ack, "%s/ack", g_prefix);
    snprintf(g_tel, sizeof g_tel, "%s/tel", g_prefix);
}

static void netLoad() {
    Preferences p;
    if (p.begin("net", true)) {
        p.getString("ssid",  g_ssid,  sizeof g_ssid);
        p.getString("pass",  g_pass,  sizeof g_pass);
        p.getString("host",  g_host,  sizeof g_host);
        g_port = p.getInt("port", g_port);
        p.getString("muser", g_muser, sizeof g_muser);
        p.getString("mpass", g_mpass, sizeof g_mpass);
        p.getString("pref",  g_prefix, sizeof g_prefix);
        p.end();
    }
    netBuildTopics();
}

static void netSave(const char *k, const char *v) {
    Preferences p;
    if (p.begin("net", false)) { p.putString(k, v); p.end(); }
}

// Comandos por Serial (monitor serie). Aplican al reiniciar.
//   ssid <nombre con espacios>   clave <texto>   broker <host>[:puerto]
//   mqttuser <x>   mqttclave <x>   prefijo <x>   net   reiniciar   olvidar
static bool netCmd(char *l) {
    char *v = strchr(l, ' ');
    if (v) { *v++ = 0; while (*v == ' ') v++; }
    if (!strcasecmp(l, "net")) {
        Serial.printf("\n[NET] ssid='%s' clave=%s\n[NET] broker=%s:%d usuario='%s'\n[NET] prefijo=%s\n[NET] conectado: wifi=%d mqtt=%d\n",
            g_ssid, g_pass[0] ? "(guardada)" : "(vacia)", g_host, g_port, g_muser, g_prefix,
            WiFi.status() == WL_CONNECTED, (int)client.connected());
        return true;
    }
    if (!strcasecmp(l, "reiniciar")) { Serial.println("\n[NET] reiniciando"); delay(200); ESP.restart(); return true; }
    if (!strcasecmp(l, "olvidar")) { Preferences p; p.begin("net", false); p.clear(); p.end(); Serial.println("\n[NET] borrado: usa valores por defecto al reiniciar"); return true; }
    if (!v || !*v) return false;
    if (!strcasecmp(l, "ssid"))      netSave("ssid", v);
    else if (!strcasecmp(l, "clave"))     netSave("pass", v);
    else if (!strcasecmp(l, "mqttuser"))  netSave("muser", v);
    else if (!strcasecmp(l, "mqttclave")) netSave("mpass", v);
    else if (!strcasecmp(l, "prefijo"))   netSave("pref", v);
    else if (!strcasecmp(l, "broker")) {
        char *c = strrchr(v, ':');
        if (c) { *c++ = 0; Preferences p; p.begin("net", false); p.putInt("port", atoi(c)); p.end(); }
        netSave("host", v);
    } else return false;
    Serial.println("\n[NET] guardado. Escribe: reiniciar");
    return true;
}

// LEDs de estado: rojo = riesgo, amarillo = directo sin riesgo, verde = seguro, azul = MQTT
static const int LED_R = 25, LED_Y = 26, LED_G = 27, LED_B = 32;
static void ledsModo(bool seguro, bool riesgo) {
    digitalWrite(LED_R, riesgo);
    digitalWrite(LED_Y, !seguro && !riesgo);
    digitalWrite(LED_G, seguro && !riesgo);
}

// MQTT topics
const char* mqtt_topic              = "rob_arm/control";   // el brazo lee aquí
const char* mqtt_status_topic       = "rob_arm/status";    // el brazo escribe aquí
const char* mqtt_conn_topic         = "rob_arm/conexion";  // online/offline
const char* mqtt_config_topic       = "rob_arm/config";         // el brazo lee: velocidad
const char* mqtt_config_state_topic = "rob_arm/config/estado";  // configuración vigente (retenido)
const char* mqtt_current_topic      = "rob_arm/corriente";      // corriente en vivo (10 Hz)
const char* mqtt_energy_topic       = "rob_arm/energia";        // resumen por movimiento
const char* mqtt_degrees_topic      = "rob_arm/grados";         // pose en vivo (solo si cambia)


// Comando del PC en curso (lo protege motionMux)
typedef struct {
    bool     activo;
    bool     seguro;                // true: una articulación a la vez
    uint32_t seq;
    int      dest[NUM_SERVOS];
    int      paso;                  // articulación en movimiento (solo modo seguro)
} PlanPC_t;

static PlanPC_t planPC       = {};
static bool     hayUltimoSeq = false;
static uint32_t ultimoSeq    = 0;   // para descartar repetidos de QoS 1

// Medición de corriente
static const int      INA_SDA_PIN        = 21;
static const int      INA_SCL_PIN        = 22;
static const uint32_t POWER_SAMPLE_MS    = 2;      // 500 muestras/s
static const uint32_t LIVE_PUBLISH_MS    = 100;    // corriente y grados en vivo: 10 Hz
static const float    SHUNT_LIMIT_MV     = 319.0f; // el INA219 satura en ±320 mV de shunt
static const uint16_t MQTT_BUFFER_SIZE   = 512;    // el resumen de energía pasa de 256 bytes
//-----------------------------------------------------

/*
  Posición a la que debe llegar cada servo.
  La escriben TaskSerial y mqttCallback, y la lee la tarea de cada servo
  (enteros de 32 bits: acceso atómico en ESP32).
*/
static volatile int targetPos[NUM_SERVOS];
static volatile int currentPos[NUM_SERVOS];

/*
  Velocidad: milisegundos que tarda cada servo en avanzar 1 grado
  (periodo de su tarea). La escribe processConfig y la lee cada tarea
  de servo en cada ciclo: el cambio aplica en el siguiente paso,
  incluso a mitad de un movimiento.
    15 ms/grado -> ~66 °/s (valor original)
*/
static const uint32_t DEFAULT_PERIOD_MS = 15;
static const uint32_t MIN_PERIOD_MS     = 5;     // ~200 °/s
static const uint32_t MAX_PERIOD_MS     = 200;   // 5 °/s

static volatile uint32_t stepPeriodMs[NUM_SERVOS];

// TaskMQTT debe (re)publicar rob_arm/config/estado
static volatile bool configDirty = false;

static Preferences prefs;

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
static void power_beginMovement(const int startPos[NUM_SERVOS]) {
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
static void power_endMovement(PowerSummary_t *out) {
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
static bool power_takeLive(float *avgMa, float *peakMa, float *avgV) {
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

// Interpreta un comando como "base50" o "codo 60"

// Nuevos objetivos + nueva generación, en una sección crítica.
// Si el brazo estaba en reposo, abre el resumen de energía.
static void aplicarObjetivos(const int nuevos[NUM_SERVOS]) {

    int  startPos[NUM_SERVOS];
    bool wasIdle;

    portENTER_CRITICAL(&motionMux);

    wasIdle = (pendingServos == 0);          // el brazo estaba en reposo
    for (int i = 0; i < NUM_SERVOS; i++)
        startPos[i] = currentPos[i];

    for (int i = 0; i < NUM_SERVOS; i++)
        targetPos[i] = nuevos[i];

    pendingServos = NUM_SERVOS;
    motionGeneration++;

    portEXIT_CRITICAL(&motionMux);

    if (wasIdle)
        power_beginMovement(startPos);       // fuera de motionMux: no se anidan spinlocks
}

static void processCommand(char *cmd) {

    if (commandMutex != NULL)
        xSemaphoreTake(commandMutex, portMAX_DELAY);

    int newTargets[NUM_SERVOS];

    portENTER_CRITICAL(&motionMux);

    for (int i = 0; i < NUM_SERVOS; i++)
        newTargets[i] = targetPos[i];

    portEXIT_CRITICAL(&motionMux);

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
            portENTER_CRITICAL(&motionMux);
            for (int i = 0; i < NUM_SERVOS; i++)
                newTargets[i] = currentPos[i];      // congelar donde están
            portEXIT_CRITICAL(&motionMux);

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
        aplicarObjetivos(newTargets);
        Serial.println("[ARM] Nuevo movimiento iniciado");
    }

    if (commandMutex != NULL)
        xSemaphoreGive(commandMutex);
}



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
static void loadPeriods() {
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
static void processConfig(char *cmd) {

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


// ---------------------------------------------------------------

// ---------------------------------------------------------------
// Protocolo del PC (brazo_pc.py y dashboard.html)
//   cmd: {"seq":12,"destino":[90,60,90,90,90,90],"modo":"directo"|"seguro"}
//   ack: {"seq":12,"modo":"seguro","dur_ms":..,"energia_J":..,"pico_mA":..,
//         "prom_mA":..,"vmin_V":..,"muestras":..,"ini":[6],"fin":[6]}
// ---------------------------------------------------------------

// Primera articulación desde 'desde' que todavía no está en su destino, o -1
static int pc_siguienteArticulacion(const int pose[NUM_SERVOS], const int dest[NUM_SERVOS], int desde) {
    for (int i = desde; i < NUM_SERVOS; i++)
        if (pose[i] != dest[i])
            return i;
    return -1;
}

// Llega por PC_PREFIJO/cmd. Se ejecuta en TaskMQTT (dentro de client.loop()).
static void processPcCommand(const byte *payload, unsigned int length) {

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, payload, length);
    if (err) {
        Serial.printf("[PC] JSON invalido: %s\n", err.c_str());
        return;
    }

    JsonArrayConst destino = doc["destino"];
    if (!doc["seq"].is<uint32_t>() || destino.isNull() || destino.size() != NUM_SERVOS) {
        Serial.println("[PC] Comando incompleto: se requiere seq y destino con 6 angulos");
        return;
    }

    uint32_t    seq    = doc["seq"];
    const char *modo   = doc["modo"] | "directo";
    bool        seguro = (strcmp(modo, "seguro") == 0);
    ledsModo(seguro, doc["riesgo"] | false);

    // Fuera de rango: se recorta (igual que main2.cpp); el ACK dice lo que se aplicó
    int dest[NUM_SERVOS];
    for (int i = 0; i < NUM_SERVOS; i++)
        dest[i] = constrain(destino[i].as<int>(), servoCfg[i].minAngle, servoCfg[i].maxAngle);

    xSemaphoreTake(commandMutex, portMAX_DELAY);

    bool ocupado, duplicado;
    int  pose[NUM_SERVOS];

    portENTER_CRITICAL(&motionMux);

    ocupado   = planPC.activo || pendingServos > 0;
    duplicado = hayUltimoSeq && seq == ultimoSeq;
    for (int i = 0; i < NUM_SERVOS; i++)
        pose[i] = currentPos[i];

    if (!ocupado && !duplicado) {
        planPC.activo = true;
        planPC.seguro = seguro;
        planPC.seq    = seq;
        planPC.paso   = -1;
        for (int i = 0; i < NUM_SERVOS; i++)
            planPC.dest[i] = dest[i];
        ultimoSeq    = seq;
        hayUltimoSeq = true;
    }

    portEXIT_CRITICAL(&motionMux);

    if (duplicado) {
        Serial.printf("[PC] seq %lu repetido (QoS 1): se ignora\n", (unsigned long)seq);
        xSemaphoreGive(commandMutex);
        return;
    }
    if (ocupado) {
        Serial.printf("[PC] seq %lu ignorado: el brazo se esta moviendo\n", (unsigned long)seq);
        xSemaphoreGive(commandMutex);
        return;
    }

    int objetivos[NUM_SERVOS];
    if (!seguro) {
        memcpy(objetivos, dest, sizeof(objetivos));            // directo: todas a la vez
    } else {
        memcpy(objetivos, pose, sizeof(objetivos));            // seguro: solo la primera
        int j = pc_siguienteArticulacion(pose, dest, 0);
        if (j >= 0)
            objetivos[j] = dest[j];

        portENTER_CRITICAL(&motionMux);
        planPC.paso = j;
        portEXIT_CRITICAL(&motionMux);
    }

    aplicarObjetivos(objetivos);
    Serial.printf("[PC] seq %lu en modo %s\n", (unsigned long)seq, seguro ? "seguro" : "directo");

    xSemaphoreGive(commandMutex);
}

// Modo seguro: al terminar una articulación, arranca la siguiente.
// Lo llama TaskMotionMonitor. Devuelve true si arrancó otra.
static bool pc_siguientePaso(const int pose[NUM_SERVOS]) {

    int objetivos[NUM_SERVOS];
    int j = -1;

    xSemaphoreTake(commandMutex, portMAX_DELAY);

    portENTER_CRITICAL(&motionMux);
    if (planPC.activo && planPC.seguro) {
        j = pc_siguienteArticulacion(pose, planPC.dest, planPC.paso + 1);
        if (j >= 0) {
            planPC.paso = j;
            for (int i = 0; i < NUM_SERVOS; i++)
                objetivos[i] = pose[i];
            objetivos[j] = planPC.dest[j];
        }
    }
    portEXIT_CRITICAL(&motionMux);

    if (j >= 0)
        aplicarObjetivos(objetivos);   // el resumen de energía sigue abierto: suma toda la secuencia

    xSemaphoreGive(commandMutex);
    return j >= 0;
}

// Fin de toda la secuencia: deja en el evento los datos del ACK
static void pc_cerrarPlan(MotionDone_t *ev) {
    portENTER_CRITICAL(&motionMux);
    ev->pc       = planPC.activo;
    ev->pcSeguro = planPC.seguro;
    ev->pcSeq    = planPC.seq;
    planPC.activo = false;
    portEXIT_CRITICAL(&motionMux);
}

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
                    else if (netCmd(buf))
                        ;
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
                // Modo seguro del PC: si faltan articulaciones, sigue con la próxima
                if (pc_siguientePaso(ev.pos))
                    continue;

                power_endMovement(&ev.power);        // energía y picos de este movimiento
                pc_cerrarPlan(&ev);                  // ¿era un comando del PC? -> ACK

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
                digitalWrite(LED_B, !digitalRead(LED_B));   // azul parpadea mientras conecta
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

// Escribe [90,60,90,90,90,90]
static bool buildIntArray(char *out, size_t size, const int v[NUM_SERVOS]) {
    int n = snprintf(out, size, "[");
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (n < 0 || (size_t)n >= size)
            return false;
        n += snprintf(out + n, size - n, "%s%d", i ? "," : "", v[i]);
    }
    if (n < 0 || (size_t)n >= size)
        return false;
    n += snprintf(out + n, size - n, "]");
    return n > 0 && (size_t)n < size;
}

/*
  PC_PREFIJO/ack (uno por comando del PC):
  {"seq":12,"modo":"seguro","dur_ms":2110,"energia_J":3.214,"pico_mA":1170.0,
   "prom_mA":619.0,"vmin_V":4.12,"muestras":1055,"ini":[...],"fin":[...]}
*/
static bool buildAckMsg(char *out, size_t size, const MotionDone_t &ev) {
    const PowerSummary_t &p = ev.power;
    char ini[48], fin[48];

    if (!buildIntArray(ini, sizeof(ini), p.startPos) ||
        !buildIntArray(fin, sizeof(fin), ev.pos))
        return false;

    int n = snprintf(out, size,
        "{\"seq\":%lu,\"modo\":\"%s\",\"dur_ms\":%lu,\"energia_J\":%.3f,"
        "\"pico_mA\":%.1f,\"prom_mA\":%.1f,\"vmin_V\":%.2f,\"muestras\":%lu,"
        "\"ini\":%s,\"fin\":%s}",
        (unsigned long)ev.pcSeq, ev.pcSeguro ? "seguro" : "directo",
        (unsigned long)p.dur_ms, p.energy_J, p.peak_mA, p.avg_mA, p.vmin_V,
        (unsigned long)p.samples, ini, fin);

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
    // Comando JSON del PC: se procesa completo, sin el recorte a 100 caracteres
    if (strcmp(topic, pc_cmd_topic) == 0) {
        processPcCommand(payload, length);
        return;
    }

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

            digitalWrite(LED_B, client.connected());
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

                        if (client.subscribe(pc_cmd_topic, 1)) {          // QoS 1, como main2.cpp
                            Serial.print("[MQTT] Suscrito a: ");
                            Serial.println(pc_cmd_topic);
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

                    // Rama del PC: ACK con el mismo seq del comando
                    if (ev.pc) {
                        char amsg[320];
                        if (!buildAckMsg(amsg, sizeof(amsg), ev))
                            Serial.println("[PC] ACK demasiado largo");
                        else if (client.publish(pc_ack_topic, amsg))
                            Serial.printf("[PC] ACK: %s\n", amsg);
                        else
                            Serial.println("[PC] Error al publicar ACK");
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
                        client.publish(pc_tel_topic, cmsg);       // PC y dashboard leen mA y V
                    }

                    int pose[NUM_SERVOS];
                    portENTER_CRITICAL(&motionMux);
                    for (int i = 0; i < NUM_SERVOS; i++)
                        pose[i] = currentPos[i];
                    portEXIT_CRITICAL(&motionMux);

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

// ---------------------------------------------------------------
// Servos
// ---------------------------------------------------------------

void initServos() {
    netLoad();
    power_init();   // el firmware original nunca lo llamaba: sin esto no hay mA, V ni energia
    for (int p : {LED_R, LED_Y, LED_G, LED_B}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }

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
#if VERSION == 2
// ---- VERSION 2: cada servo va hacia su posición objetivo ----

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



#else
// ---- VERSIONES ANTERIORES: barrido automático ----

void TaskServo1(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);
    int posServo1 = 90;
    int dirServo1 = 1;

    // Base
    // Rango de movimiento del servo 1: 0 a 180 grados

    while (1) {
        posServo1 += dirServo1;

        if (posServo1 >= 180 || posServo1 <= 0)
            dirServo1 = -dirServo1;

        servo1.write(posServo1);
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo2(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);

    int posServo2 = 90;
    int dirServo2 = 1;

    while (1) {
        posServo2 += dirServo2;

        if (posServo2 >= 150 || posServo2 <= 20)
            dirServo2 = -dirServo2;

        servo2.write(posServo2);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo3(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);

    int posServo3 = 90;
    int dirServo3 = 1;

    while (1) {
        posServo3 += dirServo3;

        if (posServo3 >= 180 || posServo3 <= 0) { //180 0
            if (posServo3 <= 0)
                Serial.println("[TaskServo3] Inicio Servo 3");

            dirServo3 = -dirServo3;
        }

        servo3.write(posServo3);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo4(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);

    int posServo4 = 90;
    int dirServo4 = 1;

    while (1) {
        posServo4 += dirServo4;

        if (posServo4 >= 181 || posServo4 <= 10) {
            if (posServo4 <= 10)
                Serial.println("[TaskServo4] Inicio Servo 4");

            dirServo4 = -dirServo4;
        }

        servo4.write(posServo4);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo5(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);

    int posServo5 = 90;
    int dirServo5 = 1;

    while (1) {
        posServo5 += dirServo5;

        if (posServo5 >= 180 || posServo5 <= 0) {
            if (posServo5 <= 0)
                Serial.println("[TaskServo5] Inicio Servo 5");

            dirServo5 = -dirServo5;
        }

        servo5.write(posServo5);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

void TaskServo6(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(15);

    int posServo6 = 90;
    int dirServo6 = 1;

    while (1) {
        posServo6 += dirServo6;

        if (posServo6 >= 150 || posServo6 <= 20) { //20 150
            if (posServo6 <= 20)
                Serial.println("[TaskServo6] Inicio Servo 6");

            dirServo6 = -dirServo6;
        }

        servo6.write(posServo6);

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

#endif // VERSION == 2