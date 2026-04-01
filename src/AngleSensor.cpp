#include "AngleSensor.h"

float AngleSensor::readThetaRadian() {
    uint16_t raw       = read_angle();
    float    angle_rad = (raw * 2.0f * M_PI) / 4096.0f; // 12-bit → radians
    float    t         = angle_rad - THETA_OFFSET;
    if (t >  M_PI) t -= 2.0f * M_PI;
    if (t < -M_PI) t += 2.0f * M_PI;
    return t;
}

uint16_t AngleSensor::read_angle() {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0E); // ANGLE register high byte
    Wire.endTransmission();
    Wire.requestFrom(AS5600_ADDR, 2);
    if (Wire.available() >= 2) {
        uint8_t high = Wire.read();
        uint8_t low  = Wire.read();
        return ((high & 0x0F) << 8) | low;
    }
    return 0; // fallback on I2C failure
}
