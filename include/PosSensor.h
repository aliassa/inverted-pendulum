#pragma once

#include <Adafruit_VL53L0X.h>

class PosSensor {
public:
    PosSensor();
    void  update();
    float get_pos() const;
private:
    static const int AVG_SIZE = 5;
    static const int OFFSET   = -30; // hardware mounting offset [mm]

    Adafruit_VL53L0X lox;
    int32_t avg_window[AVG_SIZE];
    int     ind;
    int32_t last_value;

    int32_t distance_avg() const;
};
