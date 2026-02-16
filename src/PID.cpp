#include "PID.h"

PID::PID() {
    _prev_error = 0.0f;
    _integral = 0.0f;
}

void PID::begin(uint8_t id, float kp, float ki, float kd, float min_out, float max_out) {
    _id = id;
    _kp = kp;
    _ki = ki;
    _kd = kd;
    _min_output = min_out;
    _max_output = max_out;
    _max_step = 1000.0f; // Default alto se non settato
    reset();
}

void PID::tune(float kp, float ki, float kd, float max_step) {
    _kp = kp;
    _ki = ki;
    _kd = kd;
    _max_step = max_step;
}

float PID::compute(float current_value, float reference) {
    float error = reference - current_value;
    float derivative = error - _prev_error;

    // Termini P, I, D
    float P = _kp * error;
    float D = _kd * derivative;

    // Calcolo integrale provvisorio
    float tentative_integral = _integral + error;
    float I = _ki * tentative_integral;

    float output = P + I + D;
    float raw_result = current_value + output;

    // ---- Limitazione velocità variazione (Max Step) ----
    float delta = raw_result - current_value;
    if (delta > _max_step) {
        delta = _max_step;
    } else if (delta < -_max_step) {
        delta = -_max_step;
    }

    float result = current_value + delta;

    // ---- Anti-windup (aggiorna integrale solo se non saturo) ----
    if (result >= _min_output && result <= _max_output) {
        _integral = tentative_integral;
    }

    // ---- Clamping Output Finale ----
    if (result > _max_output) {
        result = _max_output;
    } else if (result < _min_output) {
        result = _min_output;
    }

    _prev_error = error;
    return result;
}

void PID::reset() {
    _prev_error = 0.0f;
    _integral = 0.0f;
}
