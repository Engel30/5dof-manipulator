#include "RobotController.h"

RobotController::RobotController() : _driver(0x40) {
    _emergencyStop = false;
    _simulationMode = false;
}

bool RobotController::begin(int sda, int scl) {
    bool driverOk = _driver.begin(sda, scl);
    _simulationMode = !driverOk;

    if (_simulationMode) {
        Serial.println("[ROBOT] Driver PCA9685 non rilevato. Avvio in SIMULATION MODE.");
    }
    // Non ritorniamo subito false, ma inizializziamo comunque lo stato interno!

    // Inizializza PID e stati
    for (int i = 0; i < NUM_SERVOS; i++) {
        _pids[i].begin(i, 
                       PID_PARAMS[i][0], 
                       PID_PARAMS[i][1], 
                       PID_PARAMS[i][2], 
                       0.0f, 180.0f); // Min/Max Out
        _pids[i].tune(PID_PARAMS[i][0], PID_PARAMS[i][1], PID_PARAMS[i][2], PID_PARAMS[i][3]);
        
        _currentAngles[i] = SERVO_ZEROS[i];
        _targetAngles[i] = SERVO_ZEROS[i];
        
        // Posiziona subito al reset (solo se hardware presente)
        if (!_simulationMode) {
            _driver.setAngle(SERVO_CHANNELS[i], _currentAngles[i]);
        }
    }
    
    return driverOk; // Ritorna stato driver (main.cpp stamperà warning se false)
}

void RobotController::update() {
    if (_emergencyStop) return;

    for (int i = 0; i < NUM_SERVOS; i++) {
        // Calcola nuovo angolo col PID
        float next_angle = _pids[i].compute(_currentAngles[i], _targetAngles[i]);
        
        // Aggiorna stato interno
        _currentAngles[i] = next_angle;
        
        // Invia al driver
        if (!_simulationMode) {
            _driver.setAngle(SERVO_CHANNELS[i], _currentAngles[i]);
        }
    }
}

void RobotController::setTargetAngle(uint8_t id, float angle) {
    if (id < NUM_SERVOS) {
        _targetAngles[id] = angle;
    }
}

void RobotController::setTargetAngles(const float* angles) {
    for (int i = 0; i < NUM_SERVOS; i++) {
        _targetAngles[i] = angles[i];
    }
}

float RobotController::getCurrentAngle(uint8_t id) {
    if (id < NUM_SERVOS) return _currentAngles[id];
    return 0.0f;
}

float RobotController::getTargetAngle(uint8_t id) {
    if (id < NUM_SERVOS) return _targetAngles[id];
    return 0.0f;
}

void RobotController::printStatus() {
    Serial.print("[ROBOT] Angles: ");
    for(int i=0; i<NUM_SERVOS; i++) {
        Serial.printf("J%d:%.1f(->%.1f) ", i, _currentAngles[i], _targetAngles[i]);
    }
    Serial.println();
}

void RobotController::resetToZero() {
    for (int i = 0; i < NUM_SERVOS; i++) {
        _targetAngles[i] = SERVO_ZEROS[i];
    }
    _emergencyStop = false;
}

void RobotController::emergencyStop() {
    _emergencyStop = true;
    if (!_simulationMode) {
        _driver.sleep(); // Spegne PWM
    }
}
