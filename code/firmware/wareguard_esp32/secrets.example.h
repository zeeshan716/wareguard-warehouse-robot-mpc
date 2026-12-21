#ifndef SECRETS_H
#define SECRETS_H

// Copy this file to "secrets.h" in this same folder and fill in your Wi-Fi details.
// Never commit "secrets.h" — it is protected by .gitignore.

const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const int UDP_PORT_LOCAL  = 8888; // Port ESP32 listens on for MATLAB commands

#endif // SECRETS_H
