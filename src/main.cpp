#include "AngleSensor.h"
#include "DcMotor.h"
#include "PosSensor.h"
#include "config.h"

// ── Control gains ───────────────────────────────────────────────────────────
static const float KP = 90.0f;     // angle proportional gain
static const float KD =  3.0f;     // angle derivative gain
static const float KX =  0.0001f;  // position-to-angle setpoint gain

// ── Derivative low-pass ─────────────────────────────────────────────────────
static const float DERIV_CUTOFF_HZ = 8.0f;

// ── Timing ──────────────────────────────────────────────────────────────────
static const uint32_t INNER_LOOP_US   =   1000; // 1 kHz  – angle control
static const uint32_t OUTER_LOOP_US   =  20000; // 50 Hz  – position control
static const uint32_t PRINT_PERIOD_US = 500000; // 2 Hz   – serial telemetry

// ── Position controller ─────────────────────────────────────────────────────
static const float POS_REF_MM       = 200.0f; // desired cart position  [mm]
static const float POS_DEADZONE_MM  =  30.0f; // outer-loop dead zone   [mm]
static const float THETA_TARGET_MAX =  0.05f; // max tilt setpoint      [rad]

// ── Peripherals ─────────────────────────────────────────────────────────────
static DcMotor*     motor;
static AngleSensor* angle_sensor;
static PosSensor*   pos_sensor;

// ── Runtime state ────────────────────────────────────────────────────────────
static uint32_t last_inner_us = 0;
static uint32_t last_outer_us = 0;
static uint32_t last_print_us = 0;
static float    theta_target  = 0.0f;

// ── Inner-loop helpers ───────────────────────────────────────────────────────

// First-order IIR low-pass on the angle derivative.
// Static locals own the previous-sample state.
static float compute_dtheta(float theta, float dt) {
    static float theta_prev = 0.0f;
    static float dtheta_f   = 0.0f;
    float dtheta_raw = (theta - theta_prev) / dt;
    float alpha      = dt / (dt + 1.0f / (2.0f * M_PI * DERIV_CUTOFF_HZ));
    dtheta_f   = alpha * dtheta_raw + (1.0f - alpha) * dtheta_f;
    theta_prev = theta;
    return dtheta_f;
}

static float compute_ctrl(float theta, float dtheta, float theta_ref) {
    float u = -(KP * (theta - theta_ref) + KD * dtheta);
    return constrain(u, -motor->u_max, motor->u_max);
}

// ── Arduino entry points ─────────────────────────────────────────────────────

void setup() {
    Serial.begin(115200);
    disable_wifi_and_bluetooth();
    angle_sensor = new AngleSensor;
    angle_sensor->begin();
    motor      = new DcMotor;
    pos_sensor = new PosSensor;
    Serial.println("Setup complete");
}

void loop() {
    uint32_t now = micros();

    // Outer loop – position control @ 50 Hz
    if ((uint32_t)(now - last_outer_us) >= OUTER_LOOP_US) {
        pos_sensor->update();
        float pos_err = pos_sensor->get_pos() - POS_REF_MM;
        if (fabsf(pos_err) <= POS_DEADZONE_MM) {
            theta_target = 0.0f;
        } else {
            theta_target = constrain(KX * pos_err, -THETA_TARGET_MAX, THETA_TARGET_MAX);
        }
        last_outer_us = now;
    }

    // Serial telemetry @ 2 Hz
    if ((uint32_t)(now - last_print_us) >= PRINT_PERIOD_US) {
        Serial.print("pos=");
        Serial.print(pos_sensor->get_pos());
        Serial.print(" theta_target=");
        Serial.println(theta_target, 4);
        last_print_us = now;
    }

    // Inner loop – angle control @ 1 kHz
    if ((uint32_t)(now - last_inner_us) < INNER_LOOP_US)
        return;
    float dt = (now - last_inner_us) * 1e-6f;
    last_inner_us = now;

    float theta  = angle_sensor->readThetaRadian();
    float dtheta = compute_dtheta(theta, dt);
    float u      = compute_ctrl(theta, dtheta, theta_target);
    motor->motorCommand(u);
}
