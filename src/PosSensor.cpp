#include "PosSensor.h"
#include <Arduino.h>

PosSensor::PosSensor() : ind(0), last_value(0) {
    for (int i = 0; i < AVG_SIZE; i++)
        avg_window[i] = 0;
    if (!lox.begin()) {
        Serial.println("VL53L0X not found!");
    } else {
        lox.startRangeContinuous();
    }
}

int32_t PosSensor::distance_avg() const {
    int32_t sum = 0;
    for (int i = 0; i < AVG_SIZE; i++)
        sum += avg_window[i];
    return sum / AVG_SIZE;
}

void PosSensor::update() {
    if (lox.isRangeComplete()) {
        uint16_t d      = lox.readRange();
        avg_window[ind] = (int32_t)d + OFFSET;
        ind             = (ind + 1) % AVG_SIZE;
        last_value      = distance_avg();
    }
}

float PosSensor::get_pos() const {
    return static_cast<float>(last_value);
}
