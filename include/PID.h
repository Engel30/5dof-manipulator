#ifndef PID_H
#define PID_H

#include <Arduino.h>

class PID {
public:
    // Costruttore vuoto
    PID();

    // Inizializzazione (sostituisce PID_Init)
    void begin(uint8_t id, float kp, float ki, float kd, float min_out, float max_out);

    // Tuning dinamico
    void tune(float kp, float ki, float kd, float max_step);

    // Calcolo (sostituisce PID_Compute)
    float compute(float current_value, float reference);

    // Reset
    void reset();

private:
    uint8_t _id;
    float _kp, _ki, _kd;
    float _min_output, _max_output;
    float _max_step; // Limite velocità variazione

    float _prev_error;
    float _integral;
};

#endif
