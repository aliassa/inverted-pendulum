#include <stdint.h>
#include <Wire.h>
#define AS5600_ADDR 0x36

class AngleSensor {
public:
  void begin() { Wire.begin(); }   
  float readThetaRadian(); // read value in rad
private:
  const float theta_offset = 1.39f; // physical ofset due to magnet //1.42
  uint16_t read_angle(); // reads raw angle 4096 bit value
};
