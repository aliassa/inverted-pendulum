#include <Arduino.h>
#include <DcMotor.h>

// Definition of static members
MotorState DcMotor::state = MotorState::STOPPED;
float DcMotor::x_pos = 0.0f;
volatile unsigned long DcMotor::pulseCount = 0;

DcMotor::DcMotor() {
    // initialize pins
    // Setup motor control pins
    ledcSetup(pwmChannel, pwmFreq, pwmResolution);
    ledcAttachPin(motorPin, pwmChannel);
    pinMode(STBY, OUTPUT);
    pinMode(BIN1, OUTPUT);
    pinMode(BIN2, OUTPUT);
    // Setup encoder pin
    pinMode(ENCODER_A, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderISR, FALLING);
    digitalWrite(STBY, HIGH);
}

void IRAM_ATTR DcMotor::encoderISR() {
    if (state == MotorState::GOING_RIGHT) {
        pulseCount--;
    } else if (state == MotorState::GOING_LEFT) {
        pulseCount++;
    }
}

void DcMotor::update_xpos() {
    static long lastPulseCount = 0;
    long pulses = pulseCount;
    long diff = pulses - lastPulseCount;
    lastPulseCount = pulses;

    // 330 pulses per turn → convert to distance
    x_pos += diff * 0.12f;  
}
void DcMotor::stop() {
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, HIGH);
}
void DcMotor::start(MOTOR_DIR dir, uint16_t duty) {
    if( duty > maxDuty) duty = maxDuty;
    ledcWrite(pwmChannel, duty);
    if(dir == MOTOR_DIR::LEFT) {
        digitalWrite(BIN2, LOW);
        digitalWrite(BIN1, HIGH);
    } else if (dir == MOTOR_DIR::RIGHT) {
        digitalWrite(BIN1, LOW);  
        digitalWrite(BIN2, HIGH);
    }
}
void DcMotor::motorCommand(float u) {
  // u in [-1, 1], map to DIR + PWM
  if (u > 0) {
    digitalWrite(BIN1, LOW);  
    digitalWrite(BIN2, HIGH);
    state = MotorState::GOING_LEFT;
  } else {
    digitalWrite(BIN2, LOW);
    digitalWrite(BIN1, HIGH);
    state = MotorState::GOING_RIGHT;
    u = -u; // magnitude
  }

  if (u < deadband) u = 0;
  if (u > 1.0f) u = 1.0f;

  uint32_t duty = (uint32_t)(u * maxDuty);
  ledcWrite(pwmChannel, duty); // On ESP32 this maps to LEDC under Arduino core
}