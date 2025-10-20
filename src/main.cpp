#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <Adafruit_BME280.h>
#include "driver/rtc_io.h"
#include "Config.h"

#define WAKE_PIN GPIO_NUM_32
#define WAKE_ON_LOW 0
#define MEASURE_INTERVAL_SEC 60 //300  // 5 minutes

#define EEPROM_I2C_ADDR 0x50
#define EEPROM_PAGE_SIZE 64
#define EEPROM_CAPACITY_BYTES 32768UL
#define EEPROM_ADDR_LAST_REPORTED 0x0000
#define Pressure_Offset_HPA 73.3f

RTC_DATA_ATTR uint32_t tipCountTotal = 0;
RTC_DATA_ATTR uint32_t lastReportedCount = 0;
RTC_DATA_ATTR uint32_t bootCount = 0;

Adafruit_BME280 bme;
WiFiClient wifiClient;
PubSubClient mqttClient(wifiClient);

void enableWakeSources() {
  esp_sleep_enable_ext0_wakeup(WAKE_PIN, WAKE_ON_LOW);
  esp_sleep_enable_timer_wakeup((uint64_t)MEASURE_INTERVAL_SEC * 1000000ULL);
}

void goToDeepSleep() {
  enableWakeSources();
  Serial.println("Going to deep sleep...");
  Serial.flush();
  esp_deep_sleep_start();
}

bool mqttConnect() {
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  String clientId = "esp32-rain-" + String((uint32_t)esp_random(), HEX);
  unsigned long start = millis();
  while (!mqttClient.connected() && millis() - start < 5000) {
    if (mqttClient.connect(clientId.c_str())) return true;
    delay(200);
  }
  return mqttClient.connected();
}

// Convert station pressure (hPa) measured at altitude to sea-level pressure (hPa)
// using the barometric formula approximation. This is suitable for small altitude
// differences (up to a few thousand meters) and typical weather-sensor accuracy.
//
// Formula used (from NOAA/ICAO approximation):
//   p0 = p * (1 - (L * h) / (T + L * h))^(-g*M/(R*L))
// We simplify using a commonly used form:
//   p0 = p * pow(1 - (0.0065 * h) / (T + 0.0065 * h + 273.15), -5.257)
// where p is station pressure in hPa, h is altitude in meters, T is temperature in °C.
float pressureToSeaLevel(float station_hpa, float temp_c, float altitude_m) {
  if (isnan(station_hpa) || isnan(temp_c)) return NAN;
  // Apply optional static offset from Config.h first
#ifdef PRESSURE_OFFSET_HPA
  station_hpa += PRESSURE_OFFSET_HPA;
#endif
  const float lapse = 0.0065f; // temperature lapse rate K/m
  const float exponent = -5.257f;
  float temp_k = temp_c + 273.15f;
  float factor = 1.0f - (lapse * altitude_m) / (temp_k + lapse * altitude_m);
  if (factor <= 0.0f) return NAN;
  return station_hpa * powf(factor, exponent);
}

void publishTelemetry(float temp_c, float pressure_hpa, uint32_t tips_delta, uint32_t total_tips) {
  char payload[256];
  float pressure_sea_hpa = 1006.0f;
  if (!isnan(pressure_hpa) && !isnan(temp_c)) {
    pressure_sea_hpa = pressureToSeaLevel(pressure_hpa, temp_c, ALTITUDE_METERS);
  }

  if (isnan(temp_c) && isnan(pressure_hpa)) {
    snprintf(payload, sizeof(payload), "{\"temp_c\":null,\"pressure_hpa\":null,\"pressure_sea_hpa\":null,\"tips\":%u,\"total_tips\":%u}", tips_delta, total_tips);
  } else if (isnan(temp_c)) {
    snprintf(payload, sizeof(payload), "{\"temp_c\":null,\"pressure_hpa\":%.2f,\"pressure_sea_hpa\":%s,\"tips\":%u,\"total_tips\":%u}", pressure_hpa,
             isnan(pressure_sea_hpa) ? "null" : String(pressure_sea_hpa, 2).c_str(), tips_delta, total_tips);
  } else if (isnan(pressure_hpa)) {
    snprintf(payload, sizeof(payload), "{\"temp_c\":%.2f,\"pressure_hpa\":null,\"pressure_sea_hpa\":null,\"tips\":%u,\"total_tips\":%u}", temp_c, tips_delta, total_tips);
  } else {
    snprintf(payload, sizeof(payload), "{\"temp_c\":%.2f,\"pressure_hpa\":%.2f,\"pressure_sea_hpa\":%.2f,\"tips\":%u,\"total_tips\":%u}", temp_c, pressure_hpa,
             isnan(pressure_sea_hpa) ? NAN : pressure_sea_hpa, tips_delta, total_tips);
  }
  mqttClient.publish(MQTT_TOPIC, payload, true);
  Serial.printf("Published MQTT message: %s\n", payload);
}

bool validTipDebounce() {
  rtc_gpio_deinit(WAKE_PIN);
  pinMode((int)WAKE_PIN, INPUT_PULLUP); // assumes switch shorts to GND
  delay(50);
  int state = digitalRead((int)WAKE_PIN);
  return (state == LOW);
}

// new: low-level AT24C256 helpers
bool eepromWrite(uint16_t memAddress, const uint8_t *data, size_t length) {
  const uint8_t dev = EEPROM_I2C_ADDR;
  if ((uint32_t)memAddress + length > EEPROM_CAPACITY_BYTES) return false;
  while (length > 0) {
    size_t pageOffset = memAddress % EEPROM_PAGE_SIZE;
    size_t chunk = EEPROM_PAGE_SIZE - pageOffset;
    if (chunk > length) chunk = length;

    Wire.beginTransmission(dev);
    Wire.write((uint8_t)(memAddress >> 8));
    Wire.write((uint8_t)(memAddress & 0xFF));
    Wire.write(data, chunk);
    uint8_t res = Wire.endTransmission();
    if (res != 0) return false;
    // write cycle time (typical 5ms, safe to wait a bit longer)
    delay(10);

    memAddress += chunk;
    data += chunk;
    length -= chunk;
  }
  return true;
}

bool eepromRead(uint16_t memAddress, uint8_t *buffer, size_t length) {
  const uint8_t dev = EEPROM_I2C_ADDR;
  if ((uint32_t)memAddress + length > EEPROM_CAPACITY_BYTES) return false;

  Wire.beginTransmission(dev);
  Wire.write((uint8_t)(memAddress >> 8));
  Wire.write((uint8_t)(memAddress & 0xFF));
  if (Wire.endTransmission(false) != 0) return false; // send restart
  size_t read = 0;
  while (read < length) {
    size_t toReq = length - read;
    if (toReq > 32) toReq = 32; // Wire library buffer limit
    Wire.requestFrom((int)dev, (int)toReq);
    unsigned long start = millis();
    while (Wire.available() == 0 && millis() - start < 50) { /* wait */ }
    while (Wire.available() && read < length) {
      buffer[read++] = Wire.read();
    }
    if (Wire.available() == 0 && read < length && millis() - start >= 50) break;
  }
  return (read == length);
}

// helpers to persist uint32_t
uint32_t readUint32FromEEPROM(uint16_t addr) {
  uint8_t buf[4] = {0xFF,0xFF,0xFF,0xFF};
  if (!eepromRead(addr, buf, 4)) return 0xFFFFFFFFUL;
  uint32_t v = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) | ((uint32_t)buf[2] << 8) | (uint32_t)buf[3];
  return v;
}

bool writeUint32ToEEPROM(uint16_t addr, uint32_t value) {
  uint8_t buf[4];
  buf[0] = (uint8_t)(value >> 24);
  buf[1] = (uint8_t)(value >> 16);
  buf[2] = (uint8_t)(value >> 8);
  buf[3] = (uint8_t)(value & 0xFF);
  return eepromWrite(addr, buf, 4);
}

void setup() {
  Serial.begin(115200);
  delay(50);
  bootCount++;

  esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

  if (cause == ESP_SLEEP_WAKEUP_EXT0) {
    if (validTipDebounce()) {
      tipCountTotal++;
      Serial.printf("Bucket tip detected. total=%u\n", tipCountTotal);
    } else {
      Serial.println("Ext0 wake but debounce failed.");
    }
    goToDeepSleep();
  }

  Serial.println("Timer wake or cold boot - measuring and reporting.");

  Wire.begin();
  bool bme_found = bme.begin(0x76) || bme.begin(0x77);

  // read persisted lastReportedCount from EEPROM (if programmed)
  {
    uint32_t stored = readUint32FromEEPROM(EEPROM_ADDR_LAST_REPORTED);
    if (stored != 0xFFFFFFFFUL) {
      lastReportedCount = stored;
      Serial.printf("Loaded lastReportedCount from EEPROM: %u\n", lastReportedCount);
    } else {
      Serial.println("No valid lastReportedCount in EEPROM.");
    }
  }

  float temp_c = NAN;
  float pressure_hpa = NAN;
  if (bme_found) {
    temp_c = bme.readTemperature();
    pressure_hpa = 73.3f + bme.readPressure() / 100.0F; // Pa -> hPa
    Serial.printf("Temperature: %.2f C, Pressure: %.2f hPa\n", temp_c, pressure_hpa);
  } else {
    Serial.println("BME280 not found.");
  }

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  unsigned long wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) delay(50);

  if (WiFi.status() == WL_CONNECTED) {
    if (mqttConnect()) {
      uint32_t delta = tipCountTotal - lastReportedCount;
      publishTelemetry(temp_c, pressure_hpa, delta, tipCountTotal);
      lastReportedCount = tipCountTotal;
      // persist updated lastReportedCount
      if (writeUint32ToEEPROM(EEPROM_ADDR_LAST_REPORTED, lastReportedCount)) {
        Serial.printf("Persisted lastReportedCount=%u to EEPROM\n", lastReportedCount);
      } else {
        Serial.println("Failed to persist lastReportedCount to EEPROM");
      }
      mqttClient.disconnect();
      Serial.printf("Published telemetry: temp=%s pressure=%s tips_delta=%u total=%u\n",
                    isnan(temp_c) ? "null" : String(temp_c, 2).c_str(),
                    isnan(pressure_hpa) ? "null" : String(pressure_hpa, 2).c_str(),
                    delta, tipCountTotal);
    } else {
      Serial.println("MQTT connect failed.");
    }
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
  } else {
    Serial.println("WiFi connect failed.");
  }

  goToDeepSleep();
}

void loop() {
  // unused
}