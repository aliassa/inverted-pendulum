#pragma once

#include <WiFi.h>
#include "esp_wifi.h"
#include "esp_bt.h"

inline void disable_wifi_and_bluetooth() {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    esp_wifi_stop();
    esp_wifi_deinit();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
}
