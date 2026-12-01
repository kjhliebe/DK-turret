# Optional Wi-Fi credentials for esp32-vision-turret
#
# Usage:
#   cp include/wifi_secrets.example.h include/wifi_secrets.h
#   ...then edit include/wifi_secrets.h. That file is git-ignored.
#
# Defining both macros enables the UDP command listener (port 4210).
#define TURRET_WIFI_SSID "your-ssid"
#define TURRET_WIFI_PASS "your-password"
