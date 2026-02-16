#include "ServoDriver.h"
#include <Wire.h>

ServoDriver::ServoDriver(uint8_t addr) : _pca(addr), _address(addr) {
    for(int i=0; i<16; i++) _lastPulse[i] = 0;
}

bool ServoDriver::begin(int sda_pin, int scl_pin) {
    // Inizializza I2C sui pin specifici dell'ESP32-S3
    Wire.begin(sda_pin, scl_pin);
    
    // Inizializza PCA9685
    if (!_pca.begin()) {
        return false;
    }
    
    _pca.setOscillatorFrequency(27000000); // Frequenza tipica clock interno
    _pca.setPWMFreq(SERVO_FREQ);
    return true;
}

void ServoDriver::setAngle(uint8_t channel, float angle) {
    // Saturazione
    if (angle < ANGLE_MIN) angle = ANGLE_MIN;
    if (angle > ANGLE_MAX) angle = ANGLE_MAX;

    // Formula di conversione (presa dal tuo pca9685.c)
    // Value = (Angle * (511.9 - 102.4) / 180.0) + 102.4
    float value = (angle * (PULSE_MAX - PULSE_MIN) / 180.0f) + PULSE_MIN;
    
    uint16_t pulse = (uint16_t)value;

    // Filtro spam: stampa solo se cambia il pulse
    // (o se è la prima volta)
    if (pulse != _lastPulse[channel]) {
        // Stampa SEMPRE se cambia, per debug richiesto dall'utente
        Serial.printf("[PWM] Ch %d: %.1f deg -> %d pulse\n", channel, angle, pulse);
        
        _pca.setPWM(channel, 0, pulse);
        _lastPulse[channel] = pulse;
    }
}

void ServoDriver::sleep() {
    _pca.sleep();
}

void ServoDriver::wake() {
    _pca.wakeup();
}
