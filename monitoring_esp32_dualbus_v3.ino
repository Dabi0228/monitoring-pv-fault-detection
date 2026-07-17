#include <Arduino.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include "esp_wpa2.h"
#include <ArduinoJson.h>
#include <time.h>
#include <sys/time.h>
#include <math.h>

// ══════════════════════════════════════════════════════════════
//  KREDENSIAL
// ══════════════════════════════════════════════════════════════
const char* ssid         = "myITS-WiFi";
const char* eap_username = "5009221018@student.its.ac.id";
const char* eap_password = "cAr280204";
const char* ssid2        = "Hotspot_Tekfis";
const char* pass2        = "tekfis1965";

const char* mqtt_server  = "d4213da0ec7844178d978718c874eb14.s1.eu.hivemq.cloud";
const int   mqtt_port    = 8883;
const char* mqtt_user    = "Dabii";
const char* mqtt_pass    = "Mqtt1234";

// ══════════════════════════════════════════════════════════════
//  TOPICS MQTT
// ══════════════════════════════════════════════════════════════
const char* publish_topic   = "TA/Dabi/Monitor";
const char* publish_pzem    = "TA/Dabi/PZEM";
const char* publish_pyra    = "TA/Dabi/Irradiance";
const char* publish_ds18b20 = "TA/Dabi/DS18B20";
const char* publish_log     = "TA/Dabi/log";

// ══════════════════════════════════════════════════════════════
//  PIN — DUAL RS485 BUS (DITUKAR sesuai wiring fisik aktual)
// ══════════════════════════════════════════════════════════════
// Bus 1: PZEM — modul LAMA (punya DE/RE), GPIO 16/17, UART2
#define RS485_PZEM_RX   16
#define RS485_PZEM_TX   17
#define RS485_PZEM_DE    2

// Bus 2: Pyranometer — modul BARU (auto-direction, TANPA DE), GPIO 18/19, UART1
#define RS485_PYRA_RX   18
#define RS485_PYRA_TX   19

#define NTC_PIN_1   34
#define NTC_PIN_2   35

#define DS18B20_PIN   4
#define DS18B20_COUNT 4

// ══════════════════════════════════════════════════════════════
//  PARAMETER NTC
// ══════════════════════════════════════════════════════════════
#define NTC_R_SERIES  10000.0f
#define NTC_R0        10000.0f
#define NTC_BETA      3950.0f
#define NTC_T0        298.15f
#define ADC_MAX       4095.0f
#define ADC_SAMPLES   16

// ══════════════════════════════════════════════════════════════
//  PARAMETER PZEM-017
// ══════════════════════════════════════════════════════════════
#define CAL_I_SCALE    0.5011f
#define CAL_P_SCALE    0.5011f
#define CAL_V_OFFSET   0.0035f
#define CAL_V_I_COEFF -0.01579f
#define PZEM_ADDR_REG  0x01

// ══════════════════════════════════════════════════════════════
//  TIMING
// ══════════════════════════════════════════════════════════════
#define PZEM_STALE_MS  10000UL
#define PYRA_STALE_MS  30000UL
#define WIFI_RETRY_MS  15000UL
#define MQTT_RETRY_MS   5000UL

// ══════════════════════════════════════════════════════════════
//  OBJEK GLOBAL
// ══════════════════════════════════════════════════════════════
HardwareSerial    RS485_PZEM(2);   // Bus PZEM — DE manual
HardwareSerial    RS485_PYRA(1);   // Bus pyranometer — auto-direction
OneWire           oneWire(DS18B20_PIN);
DallasTemperature ds18b20(&oneWire);
WiFiClientSecure  espClient;
PubSubClient      mqttClient(espClient);

DeviceAddress ds_addr[DS18B20_COUNT] = {
  {0x28, 0x8A, 0xA8, 0xBE, 0x00, 0x00, 0x00, 0xB2},  // DS1 → Junction Box PV1
  {0x28, 0xF5, 0x3B, 0xCB, 0x00, 0x00, 0x00, 0xDE},  // DS2 → Backsheet PV1
  {0x28, 0x6B, 0x7C, 0x81, 0xE3, 0x34, 0x3C, 0x17},  // DS3 → Junction Box PV2
  {0x28, 0xB7, 0x6E, 0x15, 0x0E, 0x00, 0x00, 0x62}   // DS4 → Backsheet PV2
};

struct {
  float V = 0, I = 0, P = 0, E = 0;
  bool valid = false;
} pzem;

float irradiance = -1;

unsigned long lastDS18B20Ms = 0;
unsigned long lastPzemMs    = 0;
unsigned long lastPyraMs    = 0;
unsigned long tWifiRetry    = 0;
unsigned long tMqttRetry    = 0;
unsigned long lastAliveMs   = 0;
uint8_t       wifiAttempt   = 0;
bool          ntpSynced     = false;


// ══════════════════════════════════════════════════════════════
//  CRC16 MODBUS
// ══════════════════════════════════════════════════════════════
uint16_t crc16(uint8_t* b, uint8_t n) {
  uint16_t c = 0xFFFF;
  for (uint8_t i = 0; i < n; i++) {
    c ^= b[i];
    for (uint8_t j = 0; j < 8; j++)
      c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}


// ══════════════════════════════════════════════════════════════
//  PZEM-017 — Bus DE manual (GPIO16/17 + DE di GPIO2)
// ══════════════════════════════════════════════════════════════
void bacaPZEM() {
  uint8_t req[8] = {PZEM_ADDR_REG, 0x04, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00};
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;

  while (RS485_PZEM.available()) RS485_PZEM.read();
  digitalWrite(RS485_PZEM_DE, HIGH);
  delayMicroseconds(200);
  RS485_PZEM.write(req, 8);
  RS485_PZEM.flush();
  delay(10);
  digitalWrite(RS485_PZEM_DE, LOW);
  delay(10);

  uint8_t buf[25], idx = 0;
  unsigned long t = millis();
  while (millis() - t < 500) {
    if (RS485_PZEM.available() && idx < 21) buf[idx++] = RS485_PZEM.read();
    if (idx >= 21) break;
    if (mqttClient.connected()) mqttClient.loop();
  }

  if (idx < 21) {
    pzem.valid = false;
    Serial.println("[PZEM] Timeout / respons kurang");
    return;
  }
  if (crc16(buf, 19) != (buf[19] | (buf[20] << 8))) {
    pzem.valid = false;
    Serial.println("[PZEM] CRC error");
    return;
  }

  uint16_t r[8];
  for (int i = 0; i < 8; i++) r[i] = (buf[3 + i * 2] << 8) | buf[4 + i * 2];

  pzem.I = r[1] * 0.01f * CAL_I_SCALE;
  pzem.V = r[0] * 0.01f + CAL_V_OFFSET + CAL_V_I_COEFF * pzem.I;
  pzem.P = ((uint32_t)r[3] << 16 | r[2]) * 0.1f * CAL_P_SCALE;
  pzem.E = (uint32_t)r[5] << 16 | r[4];
  pzem.valid = true;
  lastPzemMs = millis();

  Serial.printf("[PZEM] V=%.2fV  I=%.3fA  P=%.1fW  E=%.0fWh\n",
    pzem.V, pzem.I, pzem.P, pzem.E);
}


// ══════════════════════════════════════════════════════════════
//  PYRANOMETER SN-300AL — Bus auto-direction (GPIO18/19, TANPA DE)
// ══════════════════════════════════════════════════════════════
void configPyranometer() {
  Serial.println("[PYRA] Konfigurasi otomatis...");

  RS485_PYRA.end(); delay(10);
  RS485_PYRA.begin(4800, SERIAL_8N2, RS485_PYRA_RX, RS485_PYRA_TX); delay(100);
  while (RS485_PYRA.available()) RS485_PYRA.read();

  byte cmdBaud[] = {0x01, 0x06, 0x07, 0xD1, 0x00, 0x02, 0x59, 0x46};
  RS485_PYRA.write(cmdBaud, 8); RS485_PYRA.flush();
  delay(500);
  while (RS485_PYRA.available()) RS485_PYRA.read();

  RS485_PYRA.end(); delay(10);
  RS485_PYRA.begin(9600, SERIAL_8N2, RS485_PYRA_RX, RS485_PYRA_TX); delay(200);
  while (RS485_PYRA.available()) RS485_PYRA.read();

  byte cmdAddr[] = {0x01, 0x06, 0x07, 0xD0, 0x00, 0x02, 0x08, 0x86};
  RS485_PYRA.write(cmdAddr, 8); RS485_PYRA.flush();
  delay(500);
  bool ok = RS485_PYRA.available() > 0;
  while (RS485_PYRA.available()) RS485_PYRA.read();

  Serial.println(ok ? "[PYRA] Konfigurasi berhasil!" : "[PYRA] Sudah terkonfigurasi / skip");
}

float bacaPyranometer() {
  uint8_t req[8] = {0x02, 0x03, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00};
  uint16_t c = crc16(req, 6);
  req[6] = c & 0xFF;
  req[7] = c >> 8;

  while (RS485_PYRA.available()) RS485_PYRA.read();
  RS485_PYRA.write(req, sizeof(req)); RS485_PYRA.flush();

  byte buf[20]; uint8_t n = 0;
  unsigned long t = millis();
  while (millis() - t < 400) {
    if (RS485_PYRA.available() && n < 20) buf[n++] = RS485_PYRA.read();
    if (n >= 7) break;
    if (mqttClient.connected()) mqttClient.loop();
  }

  if (n < 7) {
    Serial.println("[PYRA] Timeout / respons kurang");
    return -1;
  }

  for (uint8_t i = 0; i + 6 < n; i++) {
    if (buf[i] == 0x02 && buf[i+1] == 0x03 && buf[i+2] == 0x02) {
      uint16_t cc = crc16(&buf[i], 5);
      uint16_t cr = buf[i+5] | ((uint16_t)buf[i+6] << 8);
      if (cc == cr) {
        int raw = ((int)buf[i+3] << 8) | buf[i+4];
        if (raw >= 0 && raw <= 1800) {
          lastPyraMs = millis();
          Serial.printf("[PYRA] %.0f W/m2\n", (float)raw);
          return (float)raw;
        }
        Serial.printf("[PYRA] raw out of range: %d\n", raw);
        return -1;
      }
    }
  }
  Serial.println("[PYRA] Frame tidak valid");
  return -1;
}


// ══════════════════════════════════════════════════════════════
//  NTC
// ══════════════════════════════════════════════════════════════
float readNTC(uint8_t pin) {
  long sum = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) {
    sum += analogRead(pin);
    delay(2);
  }
  float adc   = (float)sum / ADC_SAMPLES;
  float r_ntc = NTC_R_SERIES * adc / (ADC_MAX - adc);
  float tempK = 1.0f / (1.0f / NTC_T0 + log(r_ntc / NTC_R0) / NTC_BETA);
  return tempK - 273.15f;
}


// ══════════════════════════════════════════════════════════════
//  MQTT CALLBACK
// ══════════════════════════════════════════════════════════════
void callback(char* topic, byte* payload, unsigned int length) {
  String msg = "";
  for (unsigned int i = 0; i < length; i++) msg += (char)payload[i];
  Serial.printf("[MQTT IN] %s → %s\n", topic, msg.c_str());
}


// ══════════════════════════════════════════════════════════════
//  WIFI — NON-BLOCKING
// ══════════════════════════════════════════════════════════════
void tryConnectWiFi() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);

  if (wifiAttempt == 0) {
    Serial.println("[WiFi] Trying myITS-WiFi...");
    esp_wifi_sta_wpa2_ent_set_identity((uint8_t*)eap_username, strlen(eap_username));
    esp_wifi_sta_wpa2_ent_set_username((uint8_t*)eap_username, strlen(eap_username));
    esp_wifi_sta_wpa2_ent_set_password((uint8_t*)eap_password, strlen(eap_password));
    esp_wifi_sta_wpa2_ent_enable();
    WiFi.begin(ssid);
  } else {
    Serial.println("[WiFi] Trying Hotspot_Tekfis...");
    WiFi.begin(ssid2, pass2);
  }

  wifiAttempt ^= 1;
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
}


// ══════════════════════════════════════════════════════════════
//  MQTT — NON-BLOCKING
// ══════════════════════════════════════════════════════════════
void tryConnectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  mqttClient.setKeepAlive(15);
  mqttClient.setSocketTimeout(10);

  Serial.print("[MQTT] Connecting...");
  if (mqttClient.connect("ESP32_Monitor", mqtt_user, mqtt_pass)) {
    Serial.println(" CONNECTED");
  } else {
    Serial.printf(" FAILED rc=%d\n", mqttClient.state());
  }
}


// ══════════════════════════════════════════════════════════════
//  SETUP
// ══════════════════════════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  // ── Bus PZEM: DE manual ──────────────────────────────────
  pinMode(RS485_PZEM_DE, OUTPUT);
  digitalWrite(RS485_PZEM_DE, LOW);
  RS485_PZEM.begin(9600, SERIAL_8N2, RS485_PZEM_RX, RS485_PZEM_TX);

  // ── Bus pyranometer: auto-direction, tidak perlu DE ──────
  RS485_PYRA.begin(9600, SERIAL_8N2, RS485_PYRA_RX, RS485_PYRA_TX);

  ds18b20.begin();
  ds18b20.setResolution(9);

  // ── WiFi awal (max 10 detik) ─────────────────────────────
  tryConnectWiFi();
  Serial.print("Menunggu WiFi awal");
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(500); Serial.print(".");
  }
  Serial.println(WiFi.status() == WL_CONNECTED ? " OK" : " timeout");

  // ── NTP ──────────────────────────────────────────────────
  if (WiFi.status() == WL_CONNECTED) {
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    Serial.print("NTP sync");
    time_t now = time(nullptr);
    unsigned long tNtp = millis();
    while (now < 100000 && millis() - tNtp < 8000) {
      delay(500); Serial.print("."); now = time(nullptr);
    }
    ntpSynced = (now >= 100000);
    Serial.println(ntpSynced ? " OK" : " timeout");
  }

  // ── Konfigurasi pyranometer ───────────────────────────────
  configPyranometer();

  // ── MQTT ─────────────────────────────────────────────────
  espClient.setInsecure();
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(callback);
  tryConnectMQTT();

  Serial.printf("DS18B20 ketemu: %d sensor\n", ds18b20.getDeviceCount());
  Serial.println("=== Semua sensor siap (DUAL BUS - role ditukar) ===");
}


// ══════════════════════════════════════════════════════════════
//  LOOP
// ══════════════════════════════════════════════════════════════
void loop() {

  // ── Jaga WiFi (non-blocking) ─────────────────────────────
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - tWifiRetry >= WIFI_RETRY_MS) {
      tWifiRetry = millis();
      tryConnectWiFi();
    }
  } else if (!ntpSynced) {
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    time_t now = time(nullptr);
    if (now >= 100000) {
      ntpSynced = true;
      Serial.println("[NTP] Sync berhasil (retry)");
    }
  }

  // ── Jaga MQTT (non-blocking) ─────────────────────────────
  if (WiFi.status() == WL_CONNECTED && !mqttClient.connected()) {
    if (millis() - tMqttRetry >= MQTT_RETRY_MS) {
      tMqttRetry = millis();
      tryConnectMQTT();
    }
  }

  if (mqttClient.connected()) mqttClient.loop();

  // ── Alive log tiap 10 detik ──────────────────────────────
  if (millis() - lastAliveMs >= 10000) {
    lastAliveMs = millis();
    if (mqttClient.connected()) {
      char logMsg[64];
      snprintf(logMsg, sizeof(logMsg),
        "{\"uptime\":%lu,\"wifi\":%d,\"mqtt\":%d}",
        millis() / 1000,
        WiFi.status() == WL_CONNECTED ? 1 : 0,
        mqttClient.connected() ? 1 : 0);
      mqttClient.publish(publish_log, logMsg);
    }
  }

  // ══════════════════════════════════════════════════════════
  //  BACA SENSOR — dua bus RS485 independen
  // ══════════════════════════════════════════════════════════
  irradiance = bacaPyranometer();
  bacaPZEM();

  // ── Stale detection ──────────────────────────────────────
  if (lastPyraMs > 0 && millis() - lastPyraMs > PYRA_STALE_MS) {
    irradiance = -1;
    Serial.println("[PYRA] STALE → set -1");
  }
  if (lastPzemMs > 0 && millis() - lastPzemMs > PZEM_STALE_MS) {
    pzem.V = -10; pzem.I = -10; pzem.P = -10;
    pzem.valid = false;
    Serial.println("[PZEM] STALE → set -10");
  }

  // ── NTC ──────────────────────────────────────────────────
  float temp_ntc1 = readNTC(NTC_PIN_1);
  float temp_ntc2 = readNTC(NTC_PIN_2);

  // ── DS18B20 ──────────────────────────────────────────────
  ds18b20.requestTemperatures();
  float ds1 = ds18b20.getTempC(ds_addr[0]);
  float ds2 = ds18b20.getTempC(ds_addr[1]);
  float ds3 = ds18b20.getTempC(ds_addr[2]);
  float ds4 = ds18b20.getTempC(ds_addr[3]);

  // ══════════════════════════════════════════════════════════
  //  SERIAL MONITOR
  // ══════════════════════════════════════════════════════════
  Serial.println("─────────────────────────────────────────");
  Serial.printf("Irradiance            : %s\n",
    irradiance >= 0 ? (String(irradiance, 0) + " W/m2").c_str() : "ERROR");
  Serial.printf("Suhu Konektor Kabel-  : %.1f C\n", temp_ntc1);
  Serial.printf("Suhu Konektor Kabel+  : %.1f C\n", temp_ntc2);
  Serial.printf("Suhu Junction Box PV1 : %s\n",
    ds1 == DEVICE_DISCONNECTED_C ? "DISCONNECTED" : (String(ds1, 1) + " C").c_str());
  Serial.printf("Suhu Backsheet PV1    : %s\n",
    ds2 == DEVICE_DISCONNECTED_C ? "DISCONNECTED" : (String(ds2, 1) + " C").c_str());
  Serial.printf("Suhu Junction Box PV2 : %s\n",
    ds3 == DEVICE_DISCONNECTED_C ? "DISCONNECTED" : (String(ds3, 1) + " C").c_str());
  Serial.printf("Suhu Backsheet PV2    : %s\n",
    ds4 == DEVICE_DISCONNECTED_C ? "DISCONNECTED" : (String(ds4, 1) + " C").c_str());
  Serial.printf("PZEM V=%.2fV  I=%.3fA  P=%.1fW  E=%.0fWh  valid=%s\n",
    pzem.V, pzem.I, pzem.P, pzem.E, pzem.valid ? "Y" : "N");
  Serial.printf("[Status] WiFi:%s  MQTT:%s  NTP:%s\n",
    WiFi.status() == WL_CONNECTED ? "OK" : "OFF",
    mqttClient.connected()        ? "OK" : "OFF",
    ntpSynced                     ? "OK" : "OFF");

  // ══════════════════════════════════════════════════════════
  //  PUBLISH MQTT
  // ══════════════════════════════════════════════════════════
  if (mqttClient.connected()) {

    struct timeval tv;
    gettimeofday(&tv, NULL);
    unsigned long long ts_ms =
      (unsigned long long)tv.tv_sec * 1000ULL + tv.tv_usec / 1000ULL;

    char payload[512];
    snprintf(payload, sizeof(payload),
      "{\"timestamp_ms\":%llu,"
      "\"irradiance\":%.0f,"
      "\"ntc1\":%.1f,\"ntc2\":%.1f,"
      "\"junctionbox_pv1\":%.1f,\"backsheet_pv1\":%.1f,"
      "\"junctionbox_pv2\":%.1f,\"backsheet_pv2\":%.1f,"
      "\"voltage\":%.2f,\"current\":%.3f,\"power\":%.1f}",
      ts_ms, irradiance,
      temp_ntc1, temp_ntc2,
      ds1, ds2, ds3, ds4,
      pzem.V, pzem.I, pzem.P);

    mqttClient.publish(publish_topic, payload);
    Serial.printf("[MQTT → Node-RED] %s\n", payload);

    if (pzem.valid) {
      char pzemBuf[128];
      snprintf(pzemBuf, sizeof(pzemBuf),
        "{\"voltage\":%.2f,\"current\":%.3f,\"power\":%.1f,\"energy\":%.0f}",
        pzem.V, pzem.I, pzem.P, pzem.E);
      mqttClient.publish(publish_pzem, pzemBuf);
      Serial.printf("[MQTT → PZEM] %s\n", pzemBuf);
    }

    if (irradiance >= 0) {
      char pyraBuf[48];
      snprintf(pyraBuf, sizeof(pyraBuf), "{\"irradiance\":%.0f}", irradiance);
      mqttClient.publish(publish_pyra, pyraBuf);
      Serial.printf("[MQTT → PYRA] %s\n", pyraBuf);
    }

    if (millis() - lastDS18B20Ms >= 1000) {
      lastDS18B20Ms = millis();
      char payloadDS[64];
      snprintf(payloadDS, sizeof(payloadDS),
        "{\"backsheet_pv1\":%.1f,\"backsheet_pv2\":%.1f}", ds2, ds4);
      mqttClient.publish(publish_ds18b20, payloadDS);
      Serial.printf("[MQTT → DS18B20] %s\n", payloadDS);
    }

  }

  // ── Non-blocking wait 4636ms ─────────────────────────────
  unsigned long startWait = millis();
  while (millis() - startWait < 4636) {

    if (mqttClient.connected()) mqttClient.loop();

    if (millis() - lastDS18B20Ms >= 1000) {
      lastDS18B20Ms = millis();
      ds18b20.requestTemperatures();
      float _ds2 = ds18b20.getTempC(ds_addr[1]);
      float _ds4 = ds18b20.getTempC(ds_addr[3]);

      if (mqttClient.connected()) {
        char payloadDS[64];
        snprintf(payloadDS, sizeof(payloadDS),
          "{\"backsheet_pv1\":%.1f,\"backsheet_pv2\":%.1f}", _ds2, _ds4);
        mqttClient.publish(publish_ds18b20, payloadDS);
        Serial.printf("[DS18B20 → Teman] %s\n", payloadDS);
      }
    }

    delay(10);
  }
}
