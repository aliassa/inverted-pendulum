#include "AngleSensor.h"
#include "DcMotor.h"
#include "config.h"

float Kp = 90.0f;
float Kd = 3.0f;

// Loop timing
const uint32_t LOOP_US = 1000; // 1Khz
uint32_t last_us = 0;

// Derivative filter
float theta_prev = 0.0f;
float dtheta_f = 0.0f;
float deriv_cutoff_hz = 8.0f; // low-pass on derivative

DcMotor* motor;
AngleSensor* AS5600;

void setup() {
  Serial.begin(115200);
  disable_wifi_and_bluetooth();
  AS5600 = new AngleSensor;
  AS5600->begin();
  motor = new DcMotor;
  Serial.println("Setup complete");
}

void debug_print(float theta, float u) {
  // (Optional) Debug
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint > 200) {
    lastPrint = millis();
    Serial.print("theta = ");
    Serial.print(theta, 3);
    Serial.print(" rad, u = ");
    Serial.println(u, 3);
  }
}

void loop() {
  uint32_t now = micros();
  if ((now - last_us) < LOOP_US)
    return;
  float dt = (now - last_us) * 1e-6f;
  last_us = now;

  // Read sensor
  float theta = AS5600->readThetaRadian();

  // Derivative
  float dtheta = (theta - theta_prev) / dt;
  float alpha = dt / (dt + 1.0f / (2.0f * PI * deriv_cutoff_hz));
  dtheta_f = alpha * dtheta + (1 - alpha) * dtheta_f;
  theta_prev = theta;

  // Compute control signal
  float u = -(Kp * theta + Kd * dtheta_f);

  if (u > motor->u_max)
    u = motor->u_max;
  if (u < -motor->u_max)
    u = -motor->u_max;

  // Command motor
  motor->motorCommand(u);
  // debug_print(theta, u);
}