#pragma once

// WiFi
#define WIFI_SSID "BurradooIoT"
#define WIFI_PASSWORD "2rachelle"

// MQTT
#define MQTT_BROKER "192.168.1.204"
#define MQTT_PORT 1883
#define MQTT_TOPIC "homeassistant/rainfall"

// Local site altitude (meters) used to convert station pressure to sea-level pressure.
// Set this to the elevation of your sensor above mean sea level. Example: 145 for 145 m.
#define ALTITUDE_METERS 145.0f

// Optional static pressure offset in hPa to apply to the sensor reading if you
// know a calibration bias (set to 0.0 if unknown).
#define PRESSURE_OFFSET_HPA 0.0f
