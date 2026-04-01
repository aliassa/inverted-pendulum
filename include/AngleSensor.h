#pragma once

#include <stdint.h>
#include <Wire.h>

#define AS5600_ADDR 0x36

class AngleSensor {
public:
    void  begin() { Wire.begin(); }
    float readThetaRadian();
private:
    static constexpr float THETA_OFFSET = 1.39f; // magnet mounting offset [rad]
    uint16_t read_angle();
};
