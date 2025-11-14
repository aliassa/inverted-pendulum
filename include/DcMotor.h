#include <stdint.h>

// --- Motor driver control pins ---

enum class MotorState {
    RUNNING,
    STOPPED
};

enum class MOTOR_DIR {
    LEFT,
    RIGHT
};

class DcMotor {
public:
    DcMotor();
    void stop();
    void start(MOTOR_DIR dir, uint16_t speed);
    void motorCommand(float u);
    float u_max = 1.0f;   // max PWM fraction (0..1). Limit to avoid brownouts
    float deadband = 0.03f; // ignore tiny commands
private:
    MotorState state;
    // Output limits / safety
    const int pwmFreq       = 10000;   // 16 kHz -> good for motors (less audible noise)
    const int pwmChannel    = 0;       // Use channel 0
    const int pwmResolution = 12;      // 12-bit resolution (0–4095)
    const int maxDuty = (1 << pwmResolution) - 1;
    uint16_t speed;
    MOTOR_DIR direction;
    float position;
    const int STBY      = 17;   // Standby pin
    const int BIN1      = 5;    // Motor direction pin
    const int BIN2      = 18; // set high to brake
    const int motorPin  = 19;   // Motor PWM
    const int ENCODER_A = 13;
    const uint16_t pulses_per_turn = 330;

};