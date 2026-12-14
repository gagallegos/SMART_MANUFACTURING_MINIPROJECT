// Reemplaza src/main.cpp de rob_arm. Ya NO se usa initServos() (esas tareas barren sin parar).
// ESP32: recibe comando por MQTT, mueve 6 servos grado a grado, mide corriente y manda ACK.
// Librerias: PubSubClient, ArduinoJson (v7), ESP32Servo, Adafruit INA219.
#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <Adafruit_INA219.h>

const char* WIFI_SSID = "60824";
const char* WIFI_PASS = "74255668";
const char* BROKER    = "broker.hivemq.com";
const char* PREFIJO   = "iot/Primer-Prueba/brazo01";   // IGUAL que en brazo_pc.py
const int   PIN[6]    = {23, 19, 18, 17, 16, 14};     // pines de lib/servo_control (servo1..6)
const int   RMIN[6]   = {0, 20, 0, 10, 0, 20};        // rangos de servo_control.cpp
const int   RMAX[6]   = {180, 150, 180, 180, 180, 150};
const int   DELAY_MS  = 15;                           // ms por grado en modo directo

Servo sv[6];
int pos[6] = {90, 90, 90, 90, 90, 90};
Adafruit_INA219 ina;
WiFiClient wc;
PubSubClient mq(wc);

JsonDocument cmd;
bool hayCmd = false, ocupado = false;
volatile bool parar = false;                  // PARO: lo pone /stop, lo atiende mover()

struct Med { double J = 0, sumaMA = 0, pico = 0, vmin = 99; long n = 0; uint32_t tPrev; uint32_t tTel = 0; };

void leer(float &mA, float &V) { mA = ina.getCurrent_mA(); V = ina.getBusVoltage_V(); }

void muestrear(Med &m) {
  float mA, V; leer(mA, V);
  uint32_t t = micros();
  m.J += V * (mA / 1000.0) * ((t - m.tPrev) / 1e6);   // E = V * I * dt
  m.tPrev = t; m.sumaMA += mA; m.n++;
  if (mA > m.pico) m.pico = mA;
  if (V < m.vmin) m.vmin = V;
  if (millis() - m.tTel > 200) {                       // telemetria en vivo (dashboard)
    m.tTel = millis();
    char b[64]; snprintf(b, sizeof b, "{\"mA\":%.1f,\"V\":%.2f}", mA, V);
    mq.publish((String(PREFIJO) + "/tel").c_str(), b);
  }
}

// Mueve los servos de 'g' (lista de indices) hacia destino, 1 grado por paso.
void mover(const int* g, int ng, const int* dest, int dly, Med &m) {
  bool falta = true;
  while (falta && !parar) {
    falta = false;
    for (int k = 0; k < ng; k++) {
      int i = g[k];
      if (pos[i] != dest[i]) { pos[i] += (dest[i] > pos[i]) ? 1 : -1; sv[i].write(pos[i]); falta = true; }
    }
    for (int t = 0; t < dly && !parar; t += 5) { muestrear(m); mq.loop(); delay(5); }
  }
}

void ejecutar() {
  ocupado = true; parar = false;
  int dly = constrain((int)(cmd["vel"] | DELAY_MS), 5, 100);   // ms por grado (opcional en el comando)
  int dest[6], ini[6]; const char* modo = cmd["modo"];
  for (int i = 0; i < 6; i++) { dest[i] = constrain((int)cmd["destino"][i], RMIN[i], RMAX[i]); ini[i] = pos[i]; }
  Med m; m.tPrev = micros(); uint32_t t0 = millis();
  if (strcmp(modo, "seguro") == 0) {            // un servo a la vez, misma velocidad
    for (int i = 0; i < 6; i++) { int g[1] = {i}; mover(g, 1, dest, dly, m); }
  } else {                                      // directo: todos a la vez
    int g[6] = {0, 1, 2, 3, 4, 5}; mover(g, 6, dest, dly, m);
  }
  JsonDocument ack;
  ack["seq"] = cmd["seq"]; ack["modo"] = modo;  // modo que REALMENTE se aplico
  ack["parado"] = parar; ack["vel"] = dly;
  ack["dur_ms"] = millis() - t0; ack["energia_J"] = m.J; ack["pico_mA"] = m.pico;
  ack["prom_mA"] = m.sumaMA / max(1L, m.n); ack["vmin_V"] = m.vmin; ack["muestras"] = m.n;
  for (int i = 0; i < 6; i++) { ack["ini"][i] = ini[i]; ack["fin"][i] = pos[i]; }
  String s; serializeJson(ack, s);
  mq.publish((String(PREFIJO) + "/ack").c_str(), s.c_str());
  ocupado = false;
}

void alMensaje(char* topic, byte* p, unsigned int len) {
  if (String(topic).endsWith("/stop")) { parar = true; return; }   // paro: se atiende SIEMPRE, incluso moviendose
  if (ocupado) return;                          // ignora comandos mientras se mueve
  if (!deserializeJson(cmd, p, len)) hayCmd = true;
}

void conectar() {
  while (!mq.connected()) {
    if (mq.connect(("esp32-" + String((uint32_t)ESP.getEfuseMac(), HEX)).c_str())) {
      mq.subscribe((String(PREFIJO) + "/cmd").c_str(), 1);
      mq.subscribe((String(PREFIJO) + "/stop").c_str(), 1);
    }
    else delay(2000);
  }
}

void setup() {
  Serial.begin(115200);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) delay(300);
  ina.begin();
  for (int i = 0; i < 6; i++) { sv[i].attach(PIN[i]); sv[i].write(pos[i]); }
  mq.setServer(BROKER, 1883); mq.setCallback(alMensaje); mq.setBufferSize(512);
}

void loop() {
  if (!mq.connected()) conectar();
  mq.loop();
  if (hayCmd) { hayCmd = false; ejecutar(); }
}
