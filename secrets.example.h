// Example WiFi and MQTT settings for WemosD1_C4002_Presence.
//
// Copy this file to secrets.h (in the same folder) and fill in your own values.
// secrets.h is listed in .gitignore, so your passwords stay off GitHub.
#pragma once

#define WIFI_SSID  "your-ssid"
#define WIFI_PASS  "your-wifi-password"

#define MQTT_HOST  "192.168.1.x"   // broker IP address or hostname
#define MQTT_PORT  1883
#define MQTT_USER  ""              // leave "" for an anonymous broker
#define MQTT_PASS  ""
