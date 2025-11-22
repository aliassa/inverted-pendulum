#include <stdint.h>

// --- Motor driver control pins ---

enum class MotorState {
    STOPPED = 0,
    GOING_LEFT,
    GOING_RIGHT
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
    void zero_posotion() {
        x_pos = 0.0f;
    }
    static float get_xpos() { return x_pos; }
    void motorCommand(float u);
    void update_xpos();
    float u_max = 1.0f;   // max PWM fraction (0..1). Limit to avoid brownouts
    float deadband = 0.03f; // ignore tiny commands
private:
    static void IRAM_ATTR encoderISR();
    static MotorState state;
    static float x_pos;
    static volatile unsigned long pulseCount;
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
    const uint16_t pulses_per_turn = 330;
    const int ENCODER_A = 13;
    const uint32_t UPDATE_XPOS_US = 10000; // update x pos each 10 ms (100 Hz)
};