/*
  Relay Node ESP32 - 8 relay channels controlled over MQTT (Mycodo -> Mosquitto -> ESP32)

  Library: PubSubClient (Nick O'Leary)

  Command topic (Mycodo publishes):   hydro/relay/<name>/set     payload: ON / OFF
  State topic (ESP32 publishes):      hydro/relay/<name>/state   payload: ON / OFF   (retained)
  Emergency all-off:                  hydro/relay/all/set        payload: OFF
  Node status (last will):            hydro/relay_node/status    online / offline

  Safety built in:
    - every relay is OFF at boot (commands are never retained/replayed)
    - per-channel MAX ON time (auto-off if Mycodo never sends OFF)
    - per-channel "turn off if MQTT link is lost for LINK_LOSS_MS"
*/

#include <WiFi.h>
#include <PubSubClient.h>

// ================= USER SETTINGS =================
const char *WIFI_SSID     = "Mihir";
const char *WIFI_PASSWORD = "12345678";

const char *MQTT_HOST = "10.93.4.220";   // Raspberry Pi IP
const uint16_t MQTT_PORT = 1883;
const char *MQTT_USER = "esp32";
const char *MQTT_PASS = "Test12345";
const char *MQTT_CLIENT_ID = "relay-node-1";   // must differ from the sensor node

// Most cheap relay boards are ACTIVE-LOW (IN pin LOW = relay ON). Set false if yours is active-high.
const bool RELAY_ACTIVE_LOW = true;

const uint32_t LINK_LOSS_MS = 10UL * 60UL * 1000UL;   // 10 minutes without MQTT
// =================================================

const char *TOPIC_PREFIX = "hydro/relay/";
const char *TOPIC_STATUS = "hydro/relay_node/status";

struct Relay {
  const char *name;      // used in MQTT topic - no spaces
  uint8_t pin;
  uint32_t maxOnMs;      // 0 = no limit
  bool offOnLinkLoss;    // turn off if MQTT is lost for LINK_LOSS_MS
  bool state;
  uint32_t onSince;
};

// ---- 8-channel module: equipment (change names/limits to suit) ----
Relay relays[] = {
  // name            pin  maxOnMs   offOnLoss  state  onSince
  { "grow_light",     18, 0,        false, false, 0 },
  { "water_pump",     14, 0,        false, false, 0 },
  { "oxygen_pump",    25, 0,        false, false, 0 },
  { "exhaust_fan",    26, 0,        false, false, 0 },
  { "co2_valve",      27, 300000,   true,  false, 0 },
  { "peristaltic_24v",32, 120000,   true,  false, 0 },
  { "humidifier",     33, 0,        false, false, 0 },
  { "spare",          13, 0,        true,  false, 0 },
};
const int NUM_RELAYS = sizeof(relays) / sizeof(relays[0]);

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
uint32_t lastMqttOk = 0;
bool linkLossHandled = false;

// ---------------- Relay control ----------------
void publishState(int i) {
  if (!mqtt.connected()) return;
  char topic[64];
  snprintf(topic, sizeof(topic), "%s%s/state", TOPIC_PREFIX, relays[i].name);
  mqtt.publish(topic, relays[i].state ? "ON" : "OFF", true);   // retained
}

void setRelay(int i, bool on) {
  Relay &r = relays[i];
  bool level = on ? !RELAY_ACTIVE_LOW : RELAY_ACTIVE_LOW;   // HIGH/LOW output
  digitalWrite(r.pin, level ? HIGH : LOW);
  if (on && !r.state) r.onSince = millis();
  r.state = on;
  Serial.printf("Relay %-15s -> %s\n", r.name, on ? "ON" : "OFF");
  publishState(i);
}

void allOff() {
  for (int i = 0; i < NUM_RELAYS; i++) setRelay(i, false);
}

// ---------------- MQTT callback ----------------
void onMessage(char *topic, byte *payload, unsigned int length) {
  char msg[16];
  unsigned int n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = 0;
  for (unsigned int k = 0; k < n; k++) msg[k] = toupper(msg[k]);

  bool on;
  if (!strcmp(msg, "ON") || !strcmp(msg, "1") || !strcmp(msg, "TRUE")) on = true;
  else if (!strcmp(msg, "OFF") || !strcmp(msg, "0") || !strcmp(msg, "FALSE")) on = false;
  else { Serial.printf("Ignored payload '%s' on %s\n", msg, topic); return; }

  // topic looks like hydro/relay/<name>/set
  String t(topic);
  int start = strlen(TOPIC_PREFIX);
  int end = t.lastIndexOf("/set");
  if (end <= start) return;
  String name = t.substring(start, end);

  if (name == "all") { if (!on) allOff(); return; }   // "all" only accepts OFF

  for (int i = 0; i < NUM_RELAYS; i++) {
    if (name == relays[i].name) { setRelay(i, on); return; }
  }
  Serial.printf("Unknown relay '%s'\n", name.c_str());
}

// ---------------- WiFi / MQTT ----------------
void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.printf("WiFi: connecting to %s ", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(500); Serial.print('.'); }
  if (WiFi.status() == WL_CONNECTED) Serial.printf("\nWiFi OK, IP %s\n", WiFi.localIP().toString().c_str());
  else Serial.println("\nWiFi failed, will retry");
}

void connectMQTT() {
  if (WiFi.status() != WL_CONNECTED || mqtt.connected()) return;
  Serial.printf("MQTT: connecting to %s:%u ... ", MQTT_HOST, MQTT_PORT);
  bool ok;
  if (strlen(MQTT_USER) > 0)
    ok = mqtt.connect(MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS, TOPIC_STATUS, 1, true, "offline");
  else
    ok = mqtt.connect(MQTT_CLIENT_ID, NULL, NULL, TOPIC_STATUS, 1, true, "offline");

  if (ok) {
    Serial.println("connected");
    mqtt.publish(TOPIC_STATUS, "online", true);
    char sub[48];
    snprintf(sub, sizeof(sub), "%s+/set", TOPIC_PREFIX);
    mqtt.subscribe(sub, 1);
    for (int i = 0; i < NUM_RELAYS; i++) publishState(i);   // report real state
    lastMqttOk = millis();
    linkLossHandled = false;
  } else {
    Serial.printf("failed, rc=%d\n", mqtt.state());
  }
}

// ---------------- Safety timers ----------------
void checkSafety() {
  uint32_t now = millis();

  // per-channel maximum ON time
  for (int i = 0; i < NUM_RELAYS; i++) {
    Relay &r = relays[i];
    if (r.state && r.maxOnMs > 0 && now - r.onSince >= r.maxOnMs) {
      Serial.printf("SAFETY: %s exceeded max ON time, turning OFF\n", r.name);
      setRelay(i, false);
    }
  }

  // link loss: switch off flagged channels once
  if (mqtt.connected()) {
    lastMqttOk = now;
    linkLossHandled = false;
  } else if (!linkLossHandled && now - lastMqttOk >= LINK_LOSS_MS) {
    Serial.println("SAFETY: MQTT lost too long, switching off flagged channels");
    for (int i = 0; i < NUM_RELAYS; i++)
      if (relays[i].offOnLinkLoss && relays[i].state) setRelay(i, false);
    linkLossHandled = true;
  }
}

// ---------------- Setup / loop ----------------
void setup() {
  // Set every pin to the OFF level BEFORE making it an output, so relays don't click at boot
  for (int i = 0; i < NUM_RELAYS; i++) {
    digitalWrite(relays[i].pin, RELAY_ACTIVE_LOW ? HIGH : LOW);
    pinMode(relays[i].pin, OUTPUT);
    digitalWrite(relays[i].pin, RELAY_ACTIVE_LOW ? HIGH : LOW);
  }

  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== Relay Node MQTT ===");

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setKeepAlive(30);
  lastMqttOk = millis();

  connectWiFi();
}

void loop() {
  static uint32_t lastReconnect = 0;

  if ((WiFi.status() != WL_CONNECTED || !mqtt.connected()) && millis() - lastReconnect > 5000) {
    lastReconnect = millis();
    connectWiFi();
    connectMQTT();
  }
  mqtt.loop();
  checkSafety();
}