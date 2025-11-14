#pragma once

#define DISABLE_BT_WIFI

#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_bt.h"

void disable_wifi_and_bluetooth() {
   // Turn off WiFi
  WiFi.disconnect(true);      // disconnect and erase creds
  WiFi.mode(WIFI_OFF);        // switch off wifi

  // Deinit the low-level wifi driver
  esp_wifi_stop();
  esp_wifi_deinit();

  // Disable Bluetooth controller (if you don't use BT)
  esp_bt_controller_disable();
  esp_bt_controller_deinit();
}