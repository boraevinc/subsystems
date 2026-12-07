/*
 * ESP32 DevKitC (WROVER) - bridge between bioreactorControl and the dashboard
 * ---------------------------------------------------------------------------
 *   Nano ESP32 (bioreactorControl) --UART--> this ESP32 --MQTT--> Node-RED dashboard
 *   Nano ESP32 (bioreactorControl) <--UART-- this ESP32 <--MQTT-- Node-RED dashboard
 *
 * UART: same wiring and speed as connectivity/esp32 (115200 baud)
 *   ESP32 GPIO26 (RX) <- Nano D1 (TX),  ESP32 GPIO27 (TX) -> Nano D0 (RX),  GND -- GND
 *   (GPIO16/17 are not used: on WROVER modules they belong to the PSRAM.)
 *
 * It speaks bioreactorControl's existing protocol, so that sketch needs no changes:
 *   Nano -> ESP32 every second:
 *     Temp:29.84,TempRaw:30.10,TempTarget:30.0,Heater:1,RPM:1004,RPMTarget:1000,
 *     PWM:512,pH:5.03,pHTarget:5.0,pHVolts:1.210,Pump:0
 *   ESP32 -> Nano:  "t 30"  "r 1000"  "p 5"   (0 = that subsystem off)
 *
 * MQTT topics (see dashboard/README.md):
 *   publish   ucl-bioreactor-team28/telemetry        every second, JSON
 *   publish   ucl-bioreactor-team28/setpoints/state  retained, targets the Nano reports
 *   publish   ucl-bioreactor-team28/status           retained, "online" / "offline" (Last Will)
 *   subscribe ucl-bioreactor-team28/setpoints/set    {"temperature_C":30,"pH":5,"rpm":1000}
 *
 * Setup: install PicoMQTT (Library Manager), copy secrets.example.h to secrets.h,
 * fill in the WiFi details. secrets.h is git-ignored so passwords stay off GitHub.
 *
 * Authors: Team 28 (ENGF0001 Challenge 2), Dec 2026.
 */

#include <WiFi.h>
#include <PicoMQTT.h>
#include "secrets.h"   // WIFI_USE_EDUROAM, WIFI_USER, WIFI_SSID, WIFI_PASS

#if WIFI_USE_EDUROAM
#include "esp_eap_client.h"
#endif

// ---------- MQTT ----------
const char *BROKER = "broker.hivemq.com";
const uint16_t BROKER_PORT = 1883;
const String PREFIX = "ucl-bioreactor-team28";
const String TOPIC_TELEMETRY = PREFIX + "/telemetry";
const String TOPIC_SET       = PREFIX + "/setpoints/set";
const String TOPIC_STATE     = PREFIX + "/setpoints/state";
const String TOPIC_STATUS    = PREFIX + "/status";

// ---------- UART link to the Nano ----------
#define NANO Serial2
const int NANO_RX = 26, NANO_TX = 27;
const unsigned long NANO_TIMEOUT_MS = 5000;

// Spec ranges. The Nano clamps too; checking here as well means a bad message
// from the public broker never even reaches it. 0 is allowed and means "off".
const float TEMP_MIN = 25, TEMP_MAX = 35;
const float PH_MIN = 3, PH_MAX = 7;
const float RPM_MIN = 500, RPM_MAX = 1500;

PicoMQTT::Client mqtt(BROKER, BROKER_PORT);

// Latest status from the Nano
struct Status {
  float temp, tempTarget, heater, rpm, rpmTarget, pwm, ph, phTarget, pump;
} nano;
bool haveNano = false;
unsigned long lastNanoMillis = 0;

// Setpoints from the dashboard waiting to be forwarded (set in the MQTT callback)
bool newSetpoints = false;
bool hasTemp = false, hasPh = false, hasRpm = false;
float wantTemp = 0, wantPh = 0, wantRpm = 0;

// What was last published on setpoints/state
float reportedTemp = -1, reportedPh = -1, reportedRpm = -1;
bool stateDue = false;      // confirm on the next status line even if nothing changed
bool justConnected = false;

// ------------------------------------------------------------------ helpers
// 0 or less = off; otherwise clamp into the spec range.
float limit(float v, float lo, float hi) {
  if (v <= 0) return 0;
  return v < lo ? lo : (v > hi ? hi : v);
}

// Finds "key": <number> in a small flat JSON object.
bool jsonNumber(const char *json, const char *key, float &out) {
  String pattern = String("\"") + key + "\"";
  const char *p = strstr(json, pattern.c_str());
  if (!p) return false;
  p = strchr(p + pattern.length(), ':');
  if (!p) return false;
  char *end;
  float v = strtof(p + 1, &end);
  if (end == p + 1) return false;
  out = v;
  return true;
}

void connectWiFi() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);
#if WIFI_USE_EDUROAM
  Serial.printf("Connecting to eduroam as %s\n", WIFI_USER);
  esp_eap_client_set_identity((uint8_t *)WIFI_USER, strlen(WIFI_USER));
  esp_eap_client_set_username((uint8_t *)WIFI_USER, strlen(WIFI_USER));
  esp_eap_client_set_password((uint8_t *)WIFI_PASS, strlen(WIFI_PASS));
  esp_wifi_sta_enterprise_enable();
  WiFi.begin("eduroam");
#else
  Serial.printf("Connecting to %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
#endif
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(500);
    Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? "\nWiFi connected" : "\nWiFi failed - will retry");
}

// ------------------------------------------------------------------ Nano link
// Parses one "Key:value,Key:value,..." status line. Returns false for anything
// else (e.g. "# commands: ..." help text).
bool parseStatus(char *line) {
  if (strncmp(line, "Temp:", 5) != 0) return false;
  Status s = {};
  int found = 0;
  for (char *item = strtok(line, ","); item; item = strtok(nullptr, ",")) {
    char *colon = strchr(item, ':');
    if (!colon) continue;
    *colon = '\0';
    float v = atof(colon + 1);
    if      (!strcmp(item, "Temp"))       { s.temp = v; found++; }
    else if (!strcmp(item, "TempTarget")) { s.tempTarget = v; found++; }
    else if (!strcmp(item, "Heater"))     { s.heater = v; found++; }
    else if (!strcmp(item, "RPM"))        { s.rpm = v; found++; }
    else if (!strcmp(item, "RPMTarget"))  { s.rpmTarget = v; found++; }
    else if (!strcmp(item, "PWM"))        { s.pwm = v; found++; }
    else if (!strcmp(item, "pH"))         { s.ph = v; found++; }
    else if (!strcmp(item, "pHTarget"))   { s.phTarget = v; found++; }
    else if (!strcmp(item, "Pump"))       { s.pump = v; found++; }
  }
  if (found < 9) return false;   // incomplete line
  nano = s;
  return true;
}

// Reads whatever the Nano has sent; returns true when a full status line arrived.
bool readNano() {
  static char line[256];
  static size_t len = 0;
  bool got = false;
  while (NANO.available()) {
    char c = NANO.read();
    if (c == '\r') continue;
    if (c != '\n') {
      if (len < sizeof(line) - 1) line[len++] = c;
      continue;
    }
    line[len] = '\0';
    len = 0;
    if (parseStatus(line)) got = true;
  }
  return got;
}

// ------------------------------------------------------------------ MQTT
void publishTelemetry() {
  float motor = nano.pwm / 1023.0;                 // motor PWM is 10-bit (0-1023)
  float acid = nano.pump < 0 ? 1.0 : 0.0;          // Pump: -1 acid, 1 alkali, 0 none
  float base = nano.pump > 0 ? 1.0 : 0.0;
  char json[400];
  snprintf(json, sizeof(json),
           "{\"temperature_C\":%.2f,\"pH\":%.2f,\"rpm\":%.0f,"
           "\"actuators\":{\"heater\":%.0f,\"motor\":%.2f,\"acid_pump\":%.0f,\"base_pump\":%.0f},"
           "\"setpoints\":{\"temperature_C\":%.1f,\"pH\":%.1f,\"rpm\":%.0f}}",
           nano.temp, nano.ph, nano.rpm, nano.heater, motor, acid, base,
           nano.tempTarget, nano.phTarget, nano.rpmTarget);
  mqtt.publish(TOPIC_TELEMETRY, json);
}

void publishState(bool force) {
  if (!force && nano.tempTarget == reportedTemp && nano.phTarget == reportedPh &&
      nano.rpmTarget == reportedRpm) return;
  char json[120];
  snprintf(json, sizeof(json), "{\"temperature_C\":%.1f,\"pH\":%.1f,\"rpm\":%.0f}",
           nano.tempTarget, nano.phTarget, nano.rpmTarget);
  mqtt.publish(TOPIC_STATE, json, 1, true);   // retained
  reportedTemp = nano.tempTarget; reportedPh = nano.phTarget; reportedRpm = nano.rpmTarget;
}

void onSetpoints(const char *topic, const char *payload) {
  // Keep callbacks short: store the request, loop() forwards it.
  float v;
  if (jsonNumber(payload, "temperature_C", v)) { wantTemp = limit(v, TEMP_MIN, TEMP_MAX); hasTemp = true; }
  if (jsonNumber(payload, "pH", v))            { wantPh = limit(v, PH_MIN, PH_MAX);       hasPh = true; }
  if (jsonNumber(payload, "rpm", v))           { wantRpm = limit(v, RPM_MIN, RPM_MAX);    hasRpm = true; }
  newSetpoints = hasTemp || hasPh || hasRpm;
}

void forwardSetpoints() {
  // bioreactorControl reads one command per loop (every ~100 ms), so a short
  // gap between lines keeps them from piling up.
  if (hasTemp) { NANO.printf("t %.2f\n", wantTemp); delay(150); }
  if (hasRpm)  { NANO.printf("r %.0f\n", wantRpm);  delay(150); }
  if (hasPh)   { NANO.printf("p %.2f\n", wantPh); }
  Serial.printf("-> Nano: t %.2f | r %.0f | p %.2f\n", wantTemp, wantRpm, wantPh);
  hasTemp = hasPh = hasRpm = false;
  stateDue = true;
}

// ------------------------------------------------------------------ setup/loop
void setup() {
  Serial.begin(115200);
  NANO.begin(115200, SERIAL_8N1, NANO_RX, NANO_TX);
  connectWiFi();

  mqtt.will.topic = TOPIC_STATUS;   // broker publishes "offline" if we disappear
  mqtt.will.payload = "offline";
  mqtt.will.qos = 1;
  mqtt.will.retain = true;
  mqtt.connected_callback = [] { justConnected = true; };
  mqtt.subscribe(TOPIC_SET, onSetpoints);
  mqtt.begin();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  mqtt.loop();

  if (justConnected) {
    justConnected = false;
    mqtt.publish(TOPIC_STATUS, "online", 1, true);
    if (haveNano) publishState(true);
    Serial.println("MQTT connected");
  }

  if (newSetpoints) {
    newSetpoints = false;
    forwardSetpoints();
  }

  if (readNano()) {
    haveNano = true;
    lastNanoMillis = millis();
    publishTelemetry();
    publishState(stateDue);   // the Nano's own targets are the confirmation
    stateDue = false;
  }

  if (haveNano && millis() - lastNanoMillis > NANO_TIMEOUT_MS) {
    haveNano = false;
    Serial.println("No status from the Nano - check wiring and that bioreactorControl is running");
  }
}
