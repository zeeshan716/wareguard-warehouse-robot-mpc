#ifndef SECRETS_H
#define SECRETS_H

// Copy this file to "secrets.h" in the same folder and fill in your local values.
// Never commit "secrets.h" — it is protected by .gitignore.

const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

// IP address of the laptop/PC running MATLAB hardware control
const char* MATLAB_HOST_IP = "192.168.1.100";
const int   UDP_PORT_LOCAL = 8888;
const int   UDP_PORT_PC    = 8889;

#endif // SECRETS_H
