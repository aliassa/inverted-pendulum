#include <Arduino.h>
#include "DcMotor.h"

DcMotor::DcMotor() : state(MotorState::STOPPED), direction(MOTOR_DIR::RIGHT), speed(0) {
    ledcSetup(pwmChannel, pwmFreq, pwmResolution);
    ledcAttachPin(motorPin, pwmChannel);
    pinMode(STBY,      OUTPUT);
    pinMode(BIN1,      OUTPUT);
    pinMode(BIN2,      OUTPUT);
    pinMode(ENCODER_A, INPUT_PULLUP);
    digitalWrite(STBY, HIGH);
}

void DcMotor::stop() {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
}

void DcMotor::start(MOTOR_DIR dir, uint16_t duty) {
    if (duty > (uint16_t)maxDuty) duty = maxDuty;
    ledcWrite(pwmChannel, duty);
    if (dir == MOTOR_DIR::LEFT) {
        digitalWrite(BIN2, LOW);
        digitalWrite(BIN1, HIGH);
    } else {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    }
}

void DcMotor::motorCommand(float u) {
    // Resolve direction, work with magnitude
    if (u >= 0.0f) {
        digitalWrite(BIN1, LOW);
        digitalWrite(BIN2, HIGH);
    } else {
        digitalWrite(BIN2, LOW);
        digitalWrite(BIN1, HIGH);
        u = -u;
    }

    if (u < deadband) u = 0.0f;
    if (u > 1.0f)     u = 1.0f;

    ledcWrite(pwmChannel, (uint32_t)(u * maxDuty));
}
