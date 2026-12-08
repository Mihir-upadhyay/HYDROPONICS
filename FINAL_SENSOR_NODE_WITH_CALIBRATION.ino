/*
  Sensor Node ESP32 - Phase 3: MQTT publishing + remote calibration

  Libraries: Adafruit ADS1X15, OneWire, DallasTemperature, PubSubClient
             (Preferences is built into the ESP32 core)

  ---------------- NORMAL DATA (unchanged topics) ----------------
    hydro/sensors              JSON with all values
    hydro/sensors/<name>       individual values
    New raw fields in the JSON: ph_v, ec_mv, tds_v  (watch these while calibrating)

  ---------------- CALIBRATION ----------------
  Send a command to:   hydro/cal/<sensor>/cmd        sensor = ph | ec | tds | co2
  Commands (payload):
     CAL<value>   calibrate with a known reference, e.g.
                    ph : CAL7  CAL4.01  CAL10  CAL6.86   (buffer pH)
                    ec : CAL12.88                        (mS/cm standard)
                    tds: CAL707                          (ppm of your standard)
                    co2: CAL425                          (reference ppm)
     RESET        clear that sensor's calibration
     STATUS       publish calibration values
     ABORT        stop a calibration in progress

  The node answers on:
     hydro/cal/<sensor>/status   text  (retained)
     hydro/cal/<sensor>/code     0 idle, 1 sampling, 2 success, 3 failed (retained)
     hydro/cal/state             JSON with the stored calibration values (retained)

  The same commands also work in the Serial Monitor (115200), e.g.:  ph CAL7

  While a calibration runs (about 25 s) normal publishing pauses.
  Calibration values are saved in flash and survive power cuts.
  The CO2 offset is stored inside the CO2 sensor itself (register 0x006B).
*/

#include <WiFi.h>
#include <PubSubClient.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>

// ================= USER SETTINGS =================
const char *WIFI_SSID     = "Mihir";
const char *WIFI_PASSWORD = "12345678";

const char *MQTT_HOST = "10.93.4.220";
const uint16_t MQTT_PORT = 1883;
const char *MQTT_USER = "esp32";
const char *MQTT_PASS = "Test12345";
const char *MQTT_CLIENT_ID = "sensor-node-1";

const char *TOPIC_BASE   = "hydro/sensors";
const char *TOPIC_STATUS = "hydro/sensor_node/status";
const char *CAL_PREFIX   = "hydro/cal/";

const uint32_t PUBLISH_INTERVAL_MS = 5000;

// Calibration timing: first part is "settling" (ignored), second part is averaged
const uint32_t CAL_SETTLE_MS  = 10000;
const uint32_t CAL_MEASURE_MS = 15000;
// =================================================

// ---------------- Pins ----------------
#define SDA_PIN      21
#define SCL_PIN      22
#define ONEWIRE_PIN  4
#define RS485_RX     16
#define RS485_TX     17

// ---------------- ADS1115 channels ----------------
#define CH_PH   0
#define CH_EC   1
#define CH_TDS  2
#define CH_AC   3

// ---------------- CO2 sensor (DFRobot SEN0659, Modbus RTU) ----------------
#define CO2_BAUD        9600
#define CO2_SLAVE_ADDR  0x01
#define CO2_FUNC_CODE   0x03
#define CO2_REG_ADDR    0x0000   // CO2 value (ppm)
#define CO2_CORR_REG    0x006B   // CO2 correction value, +/-1000, signed 16-bit, default 0

// ---------------- EC constants for the K=10 probe (DFRobot_EC10 library) ----------------
#define EC_RES2  (7500.0 / 0.66)
#define EC_REF   20.0

float AC_AMPS_PER_VOLT = 20.0;
float AC_NOISE_FLOOR_A = 0.15;

// ---------------- Sensor indexes ----------------
enum { S_PH = 0, S_EC = 1, S_TDS = 2, S_CO2 = 3 };
const char *SNAME[] = { "ph", "ec", "tds", "co2" };

// ---------------- Calibration data ----------------
Preferences prefs;
float   phV[3] = {0, 0, 0};       // stored probe voltage per buffer slot (pH<5.5, 5.5-8.5, >8.5)
float   phB[3] = {0, 0, 0};       // stored buffer pH per slot
uint8_t phMask = 0;               // which slots are calibrated
float   phSlope = 3.5;            // pH per volt (nominal 3.5 for the DFRobot industrial pH V2)
float   phIntercept = 0.0;        // pH = phSlope * V + phIntercept
float   ecK  = 1.0;
float   tdsK = 1.0;
int     co2Offset = 0;
bool    co2OffsetKnown = false;

// ---------------- Objects ----------------
Adafruit_ADS1115 ads;
OneWire oneWire(ONEWIRE_PIN);
DallasTemperature ds18(&oneWire);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);
bool adsOk = false;
uint8_t co2Addr = CO2_SLAVE_ADDR;

bool busy = false;
bool abortRequested = false;
struct PendingCmd { bool has; int sensor; char type; float value; };
PendingCmd pending = { false, 0, 'S', 0 };

// =====================================================================
//                          SENSOR READING
// =====================================================================
float readVolts(uint8_t ch, uint8_t samples = 10) {
  float sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += ads.computeVolts(ads.readADC_SingleEnded(ch));
    delay(2);
  }
  return sum / samples;
}

float readTempC() {
  ds18.requestTemperatures();
  float t = ds18.getTempCByIndex(0);
  if (t == DEVICE_DISCONNECTED_C || t < -50) return NAN;
  return t;
}

float phFromV(float v) { return phSlope * v + phIntercept; }

float ecFromMv(float mv, float tempC) {   // mS/cm at 25 C
  float raw = 1000.0 * mv / EC_RES2 / EC_REF * ecK * 10.0;
  return raw / (1.0 + 0.0185 * (tempC - 25.0));
}

float tdsPoly(float x) { return 133.42 * x * x * x - 255.86 * x * x + 857.39 * x; }

float tdsFromV(float v, float tempC) {    // ppm
  float cv = v / (1.0 + 0.02 * (tempC - 25.0));
  return tdsPoly(cv) * 0.5 * tdsK;
}

float readACCurrent() {
  const uint32_t windowMs = 200;
  const int maxSamples = 400;
  static float buf[400];
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < windowMs && n < maxSamples)
    buf[n++] = ads.computeVolts(ads.readADC_SingleEnded(CH_AC));
  if (n < 10) return NAN;
  float mean = 0;
  for (int i = 0; i < n; i++) mean += buf[i];
  mean /= n;
  float sq = 0;
  for (int i = 0; i < n; i++) { float d = buf[i] - mean; sq += d * d; }
  float amps = sqrtf(sq / n) * AC_AMPS_PER_VOLT;
  return (amps < AC_NOISE_FLOOR_A) ? 0.0 : amps;
}

// =====================================================================
//                          MODBUS RTU
// =====================================================================
uint16_t crc16(const uint8_t *d, uint8_t len) {
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < len; i++) {
    crc ^= d[i];
    for (uint8_t b = 0; b < 8; b++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
  }
  return crc;
}

uint8_t modbusExchange(const uint8_t *req, uint8_t len, uint8_t *resp, uint8_t maxLen) {
  while (Serial2.available()) Serial2.read();
  Serial2.write(req, len);
  Serial2.flush();
  uint8_t n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 500 && n < maxLen) {
    if (Serial2.available()) { resp[n++] = Serial2.read(); t0 = millis() - 400; }
  }
  return n;
}

bool modbusRead(uint8_t addr, uint8_t func, uint16_t reg, uint16_t &value) {
  uint8_t req[8] = { addr, func, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), 0x00, 0x01, 0, 0 };
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  uint8_t resp[16];
  uint8_t n = modbusExchange(req, 8, resp, sizeof(resp));
  if (n < 7) return false;
  if (resp[0] != addr || resp[1] != func || resp[2] != 2) return false;
  uint16_t rc = crc16(resp, 5);
  if (resp[5] != (rc & 0xFF) || resp[6] != (rc >> 8)) return false;
  value = ((uint16_t)resp[3] << 8) | resp[4];
  return true;
}

bool modbusWrite(uint8_t addr, uint16_t reg, uint16_t value) {   // function 0x06
  uint8_t req[8] = { addr, 0x06, (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF),
                     (uint8_t)(value >> 8), (uint8_t)(value & 0xFF), 0, 0 };
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;
  uint8_t resp[16];
  uint8_t n = modbusExchange(req, 8, resp, sizeof(resp));
  return (n == 8 && memcmp(req, resp, 8) == 0);      // the sensor echoes the request
}

float readCO2() {
  uint16_t v;
  return modbusRead(co2Addr, CO2_FUNC_CODE, CO2_REG_ADDR, v) ? (float)v : NAN;
}

bool readCo2Offset(int &off) {
  uint16_t v;
  if (!modbusRead(co2Addr, 0x03, CO2_CORR_REG, v)) return false;
  off = (int16_t)v;
  return true;
}

// =====================================================================
//                     CALIBRATION STORAGE
// =====================================================================
void computePhFit() {
  int n = 0;
  double sx = 0, sy = 0, sxx = 0, sxy = 0, lastX = 0, lastY = 0;
  for (int i = 0; i < 3; i++) {
    if (phMask & (1 << i)) {
      double x = phV[i], y = phB[i];
      sx += x; sy += y; sxx += x * x; sxy += x * y;
      lastX = x; lastY = y; n++;
    }
  }
  if (n == 0) { phSlope = 3.5; phIntercept = 0.0; return; }
  double den = n * sxx - sx * sx;
  if (n == 1 || fabs(den) < 1e-9) {
    phSlope = 3.5;
    phIntercept = lastY - 3.5 * lastX;
    return;
  }
  phSlope = (n * sxy - sx * sy) / den;
  phIntercept = (sy - phSlope * sx) / n;
}

void savePh() {
  char k[8];
  for (int i = 0; i < 3; i++) {
    snprintf(k, sizeof(k), "pv%d", i); prefs.putFloat(k, phV[i]);
    snprintf(k, sizeof(k), "pb%d", i); prefs.putFloat(k, phB[i]);
  }
  prefs.putUChar("pmask", phMask);
}

void loadCalibration() {
  prefs.begin("cal", false);
  char k[8];
  for (int i = 0; i < 3; i++) {
    snprintf(k, sizeof(k), "pv%d", i); phV[i] = prefs.getFloat(k, 0);
    snprintf(k, sizeof(k), "pb%d", i); phB[i] = prefs.getFloat(k, 0);
  }
  phMask = prefs.getUChar("pmask", 0);
  ecK  = prefs.getFloat("eck", 1.0);
  tdsK = prefs.getFloat("tdsk", 1.0);
  computePhFit();
  Serial.printf("Loaded cal: pH slope=%.3f int=%.3f (points mask %u) | EC K=%.4f | TDS K=%.4f\n",
                phSlope, phIntercept, phMask, ecK, tdsK);
}

int phPointCount() {
  int n = 0;
  for (int i = 0; i < 3; i++) if (phMask & (1 << i)) n++;
  return n;
}

// =====================================================================
//                     MQTT STATUS HELPERS
// =====================================================================
void setStatus(int s, int code, const char *msg) {
  Serial.printf("CAL[%s] code=%d  %s\n", SNAME[s], code, msg);
  if (!mqtt.connected()) return;
  char t[48], c[4];
  snprintf(t, sizeof(t), "%s%s/status", CAL_PREFIX, SNAME[s]);
  mqtt.publish(t, msg, true);
  snprintf(t, sizeof(t), "%s%s/code", CAL_PREFIX, SNAME[s]);
  snprintf(c, sizeof(c), "%d", code);
  mqtt.publish(t, c, true);
}

void publishCalState() {
  if (!mqtt.connected()) return;
  String j = "{";
  j += "\"ph_slope\":" + String(phSlope, 4);
  j += ",\"ph_intercept\":" + String(phIntercept, 4);
  j += ",\"ph_points\":" + String(phPointCount());
  j += ",\"ec_k\":" + String(ecK, 4);
  j += ",\"tds_k\":" + String(tdsK, 4);
  if (co2OffsetKnown) j += ",\"co2_offset\":" + String(co2Offset);
  j += "}";
  mqtt.publish("hydro/cal/state", j.c_str(), true);
}

// =====================================================================
//                     SAMPLING FOR CALIBRATION
// =====================================================================
void serialCommands();   // forward declaration

float sampleValue(int s) {
  switch (s) {
    case S_PH:  return readVolts(CH_PH, 4);
    case S_EC:  return readVolts(CH_EC, 4) * 1000.0;   // mV
    case S_TDS: return readVolts(CH_TDS, 4);
    case S_CO2: return readCO2();
  }
  return NAN;
}

// returns 0 = ok, 1 = aborted, 2 = too few valid samples
int collectSamples(int s, float &mean, float &sd) {
  const uint32_t total = CAL_SETTLE_MS + CAL_MEASURE_MS;
  uint32_t t0 = millis(), lastStep = 0, lastProg = 0;
  double sum = 0, sum2 = 0;
  int n = 0;
  abortRequested = false;

  while (millis() - t0 < total) {
    mqtt.loop();
    serialCommands();
    if (abortRequested) return 1;

    if (millis() - lastStep >= 250) {
      lastStep = millis();
      float v = sampleValue(s);
      if (millis() - t0 >= CAL_SETTLE_MS && !isnan(v)) { sum += v; sum2 += (double)v * v; n++; }
    }
    if (millis() - lastProg >= 3000) {
      lastProg = millis();
      char b[32];
      snprintf(b, sizeof(b), "SAMPLING %u%%", (unsigned)((millis() - t0) * 100 / total));
      setStatus(s, 1, b);
    }
    delay(5);
  }
  if (n < 10) return 2;
  mean = sum / n;
  double var = sum2 / n - (double)mean * mean;
  sd = var > 0 ? sqrt(var) : 0;
  return 0;
}

// common checks; returns true if the measurement is usable
bool sampleOrFail(int s, float &mean, float &sd, float maxSdAbs, float maxSdRel, float minMean) {
  if (s != S_CO2 && !adsOk) { setStatus(s, 3, "FAIL: ADS1115 not found"); return false; }
  setStatus(s, 1, "SAMPLING 0%");
  int r = collectSamples(s, mean, sd);
  if (r == 1) { setStatus(s, 3, "FAIL: aborted"); return false; }
  if (r == 2) { setStatus(s, 3, "FAIL: no valid readings"); return false; }
  if (mean < minMean) { setStatus(s, 3, "FAIL: no signal (probe in liquid?)"); return false; }
  float limit = maxSdAbs > 0 ? maxSdAbs : maxSdRel * fabsf(mean);
  if (sd > limit) {
    char b[48];
    snprintf(b, sizeof(b), "FAIL: unstable (sd=%.4f), wait and retry", sd);
    setStatus(s, 3, b);
    return false;
  }
  return true;
}

// =====================================================================
//                     CALIBRATION ROUTINES
// =====================================================================
void calPH(float buffer) {
  if (buffer < 0 || buffer > 14) { setStatus(S_PH, 3, "FAIL: buffer must be 0-14"); return; }
  float mean, sd;
  if (!sampleOrFail(S_PH, mean, sd, 0.010, 0, -100)) return;   // volts, sd <= 10 mV

  int slot = buffer < 5.5 ? 0 : (buffer <= 8.5 ? 1 : 2);
  float oldV = phV[slot], oldB = phB[slot];
  uint8_t oldMask = phMask;
  phV[slot] = mean; phB[slot] = buffer; phMask |= (1 << slot);
  computePhFit();

  if (phPointCount() >= 2 && (phSlope < 2.5 || phSlope > 4.5)) {
    char b[64];
    snprintf(b, sizeof(b), "FAIL: slope %.2f out of range, check probe/buffer", phSlope);
    phV[slot] = oldV; phB[slot] = oldB; phMask = oldMask;
    computePhFit();
    setStatus(S_PH, 3, b);
    return;
  }
  savePh();
  char b[80];
  snprintf(b, sizeof(b), "OK pH%.2f at %.4fV, slope=%.3f int=%.3f points=%d",
           buffer, mean, phSlope, phIntercept, phPointCount());
  setStatus(S_PH, 2, b);
  publishCalState();
}

void calEC(float solution) {   // solution in mS/cm (K=10 probe: use 12.88)
  if (solution < 1.0 || solution > 20.0) { setStatus(S_EC, 3, "FAIL: solution must be 1-20 mS/cm"); return; }
  float mean, sd;
  if (!sampleOrFail(S_EC, mean, sd, 0, 0.015, 20.0)) return;   // mV, sd <= 1.5%

  float t = readTempC();
  if (isnan(t)) t = 25.0;
  float comp = solution * (1.0 + 0.0185 * (t - 25.0));
  float k = EC_RES2 * EC_REF * comp / 1000.0 / mean / 10.0;
  if (k < 0.5 || k > 1.5) {
    char b[64];
    snprintf(b, sizeof(b), "FAIL: K=%.3f out of 0.5-1.5, wrong solution/probe?", k);
    setStatus(S_EC, 3, b);
    return;
  }
  ecK = k;
  prefs.putFloat("eck", ecK);
  char b[64];
  snprintf(b, sizeof(b), "OK K=%.4f (%.2f mS/cm at %.1fC)", ecK, solution, t);
  setStatus(S_EC, 2, b);
  publishCalState();
}

void calTDS(float ppm) {
  if (ppm < 10 || ppm > 5000) { setStatus(S_TDS, 3, "FAIL: standard must be 10-5000 ppm"); return; }
  float mean, sd;
  if (!sampleOrFail(S_TDS, mean, sd, 0, 0.02, 0.05)) return;   // volts, sd <= 2%

  float t = readTempC();
  if (isnan(t)) t = 25.0;
  float cv = mean / (1.0 + 0.02 * (t - 25.0));
  float base = tdsPoly(cv) * 0.5;
  if (base <= 0) { setStatus(S_TDS, 3, "FAIL: no signal"); return; }
  float k = ppm / base;
  if (k < 0.25 || k > 4.0) {
    char b[64];
    snprintf(b, sizeof(b), "FAIL: K=%.3f out of 0.25-4, wrong standard?", k);
    setStatus(S_TDS, 3, b);
    return;
  }
  tdsK = k;
  prefs.putFloat("tdsk", tdsK);
  char b[64];
  snprintf(b, sizeof(b), "OK K=%.4f (%.0f ppm at %.1fC)", tdsK, ppm, t);
  setStatus(S_TDS, 2, b);
  publishCalState();
}

void calCO2(float ref) {
  if (ref < 300 || ref > 5000) { setStatus(S_CO2, 3, "FAIL: reference must be 300-5000 ppm"); return; }
  if (millis() < 90000UL) { setStatus(S_CO2, 3, "FAIL: sensor warming up, wait 90 s after power-on"); return; }

  int curOff;
  if (!readCo2Offset(curOff)) { setStatus(S_CO2, 3, "FAIL: CO2 sensor not responding"); return; }
  delay(250);

  float mean, sd;
  if (!sampleOrFail(S_CO2, mean, sd, 20.0, 0, 0)) return;      // ppm, sd <= 20

  int newOff = curOff + (int)lroundf(ref - mean);
  if (newOff > 1000 || newOff < -1000) {
    char b[64];
    snprintf(b, sizeof(b), "FAIL: needed offset %d is beyond +/-1000", newOff);
    setStatus(S_CO2, 3, b);
    return;
  }
  delay(250);
  if (!modbusWrite(co2Addr, CO2_CORR_REG, (uint16_t)(int16_t)newOff)) {
    setStatus(S_CO2, 3, "FAIL: could not write offset to sensor");
    return;
  }
  delay(250);
  int check;
  if (readCo2Offset(check) && check == newOff) {
    co2Offset = newOff; co2OffsetKnown = true;
    char b[80];
    snprintf(b, sizeof(b), "OK offset %d -> %d ppm (read %.0f, ref %.0f)", curOff, newOff, mean, ref);
    setStatus(S_CO2, 2, b);
    publishCalState();
  } else {
    setStatus(S_CO2, 3, "FAIL: offset write not confirmed");
  }
}

void resetCal(int s) {
  switch (s) {
    case S_PH:
      phMask = 0; savePh(); computePhFit();
      setStatus(S_PH, 0, "RESET: default slope 3.5, offset 0");
      break;
    case S_EC:
      ecK = 1.0; prefs.putFloat("eck", ecK);
      setStatus(S_EC, 0, "RESET: K=1.0");
      break;
    case S_TDS:
      tdsK = 1.0; prefs.putFloat("tdsk", tdsK);
      setStatus(S_TDS, 0, "RESET: K=1.0");
      break;
    case S_CO2:
      if (modbusWrite(co2Addr, CO2_CORR_REG, 0)) {
        co2Offset = 0; co2OffsetKnown = true;
        setStatus(S_CO2, 0, "RESET: offset 0");
      } else {
        setStatus(S_CO2, 3, "FAIL: CO2 sensor not responding");
      }
      break;
  }
  publishCalState();
}

// =====================================================================
//                     COMMAND HANDLING
// =====================================================================
int sensorIndex(const char *name) {
  for (int i = 0; i < 4; i++) if (strcasecmp(name, SNAME[i]) == 0) return i;
  return -1;
}

void handleCommand(const char *sname, const char *raw) {
  int s = sensorIndex(sname);
  if (s < 0) { Serial.printf("Unknown sensor '%s' (use ph, ec, tds, co2)\n", sname); return; }

  char msg[24];
  size_t n = 0;
  while (*raw == ' ') raw++;
  while (*raw && n < sizeof(msg) - 1) msg[n++] = toupper(*raw++);
  while (n > 0 && (msg[n - 1] == ' ' || msg[n - 1] == '\r' || msg[n - 1] == '\n')) n--;
  msg[n] = 0;

  if (!strcmp(msg, "ABORT")) { if (busy) abortRequested = true; return; }
  if (busy) { Serial.println("Calibration busy, command ignored"); return; }

  if (!strcmp(msg, "STATUS"))      pending = { true, s, 'S', 0 };
  else if (!strcmp(msg, "RESET"))  pending = { true, s, 'R', 0 };
  else if (!strncmp(msg, "CAL", 3)) {
    const char *p = msg + 3;
    while (*p == ' ' || *p == ':' || *p == '=') p++;
    if (!(isdigit((unsigned char)*p) || *p == '.')) { setStatus(s, 3, "FAIL: use CAL<number>, e.g. CAL7"); return; }
    pending = { true, s, 'C', (float)atof(p) };
  } else {
    setStatus(s, 3, "FAIL: unknown command (CAL<n>, RESET, STATUS, ABORT)");
  }
}

void runPending() {
  PendingCmd c = pending;
  pending.has = false;
  busy = true;
  switch (c.type) {
    case 'S': {
      if (c.sensor == S_CO2) { int o; if (readCo2Offset(o)) { co2Offset = o; co2OffsetKnown = true; } }
      publishCalState();
      setStatus(c.sensor, 0, "IDLE");
      break;
    }
    case 'R': resetCal(c.sensor); break;
    case 'C':
      if (c.sensor == S_PH)  calPH(c.value);
      if (c.sensor == S_EC)  calEC(c.value);
      if (c.sensor == S_TDS) calTDS(c.value);
      if (c.sensor == S_CO2) calCO2(c.value);
      break;
  }
  busy = false;
}

void onMessage(char *topic, byte *payload, unsigned int length) {
  // topic: hydro/cal/<sensor>/cmd
  String t(topic);
  int start = strlen(CAL_PREFIX);
  int end = t.lastIndexOf("/cmd");
  if (end <= start) return;
  String sensor = t.substring(start, end);
  char msg[24];
  unsigned int n = length < sizeof(msg) - 1 ? length : sizeof(msg) - 1;
  memcpy(msg, payload, n);
  msg[n] = 0;
  handleCommand(sensor.c_str(), msg);
}

void serialCommands() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (line.length()) {
        int sp = line.indexOf(' ');
        if (sp < 0) Serial.println("Format: <ph|ec|tds|co2> <CAL<value>|RESET|STATUS|ABORT>");
        else handleCommand(line.substring(0, sp).c_str(), line.substring(sp + 1).c_str());
        line = "";
      }
    } else if (line.length() < 40) {
      line += c;
    }
  }
}

// =====================================================================
//                     WiFi / MQTT
// =====================================================================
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
    char sub[40];
    snprintf(sub, sizeof(sub), "%s+/cmd", CAL_PREFIX);
    mqtt.subscribe(sub, 1);
    publishCalState();
  } else {
    Serial.printf("failed, rc=%d\n", mqtt.state());
  }
}

void publishValue(const char *name, float v, int decimals) {
  if (isnan(v)) return;
  char topic[64], payload[24];
  snprintf(topic, sizeof(topic), "%s/%s", TOPIC_BASE, name);
  dtostrf(v, 0, decimals, payload);
  mqtt.publish(topic, payload);
}

void addJson(String &s, const char *key, float v, int decimals) {
  if (isnan(v)) return;
  if (s.length() > 1) s += ",";
  s += "\"";
  s += key;
  s += "\":";
  s += String(v, decimals);
}

void readAndPublish() {
  float temp = readTempC();
  float tc = isnan(temp) ? 25.0 : temp;
  float co2 = readCO2();
  float ph = NAN, ec = NAN, tds = NAN, ac = NAN;
  float vph = NAN, vec = NAN, vtds = NAN;
  if (adsOk) {
    vph  = readVolts(CH_PH);
    vec  = readVolts(CH_EC) * 1000.0;     // mV
    vtds = readVolts(CH_TDS);
    ph  = phFromV(vph);
    ec  = ecFromMv(vec, tc);
    tds = tdsFromV(vtds, tc);
    ac  = readACCurrent();
  }

  Serial.printf("T=%.2f C | CO2=%.0f ppm | pH=%.2f (%.3fV) | EC=%.3f mS/cm (%.0fmV) | TDS=%.0f ppm (%.3fV) | I=%.2f A\n",
                temp, co2, ph, vph, ec, vec, tds, vtds, ac);

  if (!mqtt.connected()) { Serial.println("MQTT not connected, skipping publish"); return; }

  String json = "{";
  addJson(json, "temp_c", temp, 2);
  addJson(json, "co2_ppm", co2, 0);
  addJson(json, "ph", ph, 2);
  addJson(json, "ec_ms_cm", ec, 3);
  addJson(json, "tds_ppm", tds, 0);
  addJson(json, "ac_current_a", ac, 2);
  addJson(json, "ph_v", vph, 4);
  addJson(json, "ec_mv", vec, 1);
  addJson(json, "tds_v", vtds, 4);
  json += "}";
  mqtt.publish(TOPIC_BASE, json.c_str());

  publishValue("temp_c", temp, 2);
  publishValue("co2_ppm", co2, 0);
  publishValue("ph", ph, 2);
  publishValue("ec_ms_cm", ec, 3);
  publishValue("tds_ppm", tds, 0);
  publishValue("ac_current_a", ac, 2);
}

// =====================================================================
//                     SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== Sensor Node MQTT + Calibration ===");

  loadCalibration();

  Wire.begin(SDA_PIN, SCL_PIN);
  adsOk = ads.begin(0x48);
  if (adsOk) {
    ads.setGain(GAIN_ONE);
    ads.setDataRate(RATE_ADS1115_860SPS);
    Serial.println("ADS1115 OK");
  } else {
    Serial.println("ADS1115 NOT FOUND");
  }

  ds18.begin();
  Serial2.begin(CO2_BAUD, SERIAL_8N1, RS485_RX, RS485_TX);

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMessage);
  mqtt.setBufferSize(512);
  mqtt.setKeepAlive(30);

  connectWiFi();
  Serial.println("Serial calibration commands: <ph|ec|tds|co2> <CAL<value>|RESET|STATUS|ABORT>");
}

void loop() {
  static uint32_t lastReconnect = 0;
  static uint32_t lastPublish = 0;

  if ((WiFi.status() != WL_CONNECTED || !mqtt.connected()) && millis() - lastReconnect > 5000) {
    lastReconnect = millis();
    connectWiFi();
    connectMQTT();
  }
  mqtt.loop();
  serialCommands();

  if (pending.has && !busy) runPending();

  if (millis() - lastPublish >= PUBLISH_INTERVAL_MS) {
    lastPublish = millis();
    readAndPublish();
  }
}