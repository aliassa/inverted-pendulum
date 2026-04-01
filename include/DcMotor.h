#pragma once

#include <stdint.h>

enum class MotorState { RUNNING, STOPPED };
enum class MOTOR_DIR  { LEFT, RIGHT };

class DcMotor {
public:
    DcMotor();
    void stop();
    void start(MOTOR_DIR dir, uint16_t duty);
    void motorCommand(float u);

    float u_max    = 1.0f;   // max PWM fraction [0..1]
    float deadband = 0.03f;  // suppress commands below this threshold

private:
    MotorState state;

    const int pwmFreq       = 10000; // 10 kHz PWM (less audible noise)
    const int pwmChannel    = 0;
    const int pwmResolution = 12;    // 12-bit → 0–4095
    const int maxDuty       = (1 << 12) - 1;

    MOTOR_DIR direction;
    uint16_t  speed;

    const int STBY      = 17;
    const int BIN1      = 5;
    const int BIN2      = 18;
    const int motorPin  = 19;
    const int ENCODER_A = 13;

    static const uint16_t PULSES_PER_TURN = 330;
};
