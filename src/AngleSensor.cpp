#include "AngleSensor.h"

float AngleSensor::readThetaRadian() {
    uint16_t rawAngle = read_angle();
    float raw_and_rad =  (rawAngle * 2 * M_PI) / 4096.0;  // 12-bit resolution // 0 rad == 1.42
    float t = raw_and_rad - theta_offset;
    if (t >  M_PI) t -= 2*M_PI;
    if (t < -M_PI) t += 2*M_PI;
    return t;
}

uint16_t AngleSensor::read_angle() {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(0x0E);  // high byte of ANGLE register
    Wire.endTransmission();
    Wire.requestFrom(AS5600_ADDR, 2);
    if (Wire.available() >= 2) {
        uint8_t high = Wire.read();
        uint8_t low  = Wire.read();
        return ((high & 0x0F) << 8) | low;
    }
    return 0;  // fallback if read fails
}
