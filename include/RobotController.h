#ifndef ROBOT_CONTROLLER_H
#define ROBOT_CONTROLLER_H

#include <Arduino.h>
#include "PID.h"
#include "ServoDriver.h"

#define NUM_SERVOS 5

// Mappatura canali PCA9685 (dal tuo main.c)
const int SERVO_CHANNELS[NUM_SERVOS] = {7, 0, 1, 2, 3};

// Angoli di riposo (dal tuo main.c)
const float SERVO_ZEROS[NUM_SERVOS] = {90.0f, 180.0f, 10.0f, 90.0f, 90.0f};

// PID Tuning (KP, KI, KD, MaxStep) - Esempio placeholder, da tunare
const float PID_PARAMS[NUM_SERVOS][4] = {
    {0.5f, 0.0f, 0.0f, 1.0f}, // Servo 0
    {0.5f, 0.0f, 0.0f, 1.0f}, // Servo 1
    {0.5f, 0.0f, 0.0f, 1.0f}, // Servo 2
    {0.5f, 0.0f, 0.0f, 1.0f}, // Servo 3
    {0.5f, 0.0f, 0.0f, 1.0f}  // Servo 4
};

class RobotController {
public:
    RobotController();

    // Setup hardware
    bool begin(int sda, int scl);

    // Loop di controllo (da chiamare ad alta frequenza, es. 100Hz)
    void update();

    // Imposta target (usato da IK o Web)
    void setTargetAngle(uint8_t id, float angle);
    void setTargetAngles(const float* angles);

    // Leggi stato corrente
    float getCurrentAngle(uint8_t id);
    float getTargetAngle(uint8_t id);
    
    // Debug
    void printStatus();
    
    // Reset/Emergenza
    void resetToZero();
    void emergencyStop();

private:
    ServoDriver _driver;
    PID _pids[NUM_SERVOS];
    
    float _currentAngles[NUM_SERVOS];
    float _targetAngles[NUM_SERVOS];
    
    bool _emergencyStop;
    bool _simulationMode;
};

#endif
