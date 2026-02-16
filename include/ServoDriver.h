#ifndef SERVO_DRIVER_H
#define SERVO_DRIVER_H

#include <Arduino.h>
#include <Adafruit_PWMServoDriver.h>

// Configurazioni Servo Standard
#define SERVO_FREQ 50
#define ANGLE_MIN 0.0f
#define ANGLE_MAX 180.0f

// Calibrazione Pulse Width (uguale al tuo codice STM32)
// 0 deg = 102.4 count (0.5ms), 180 deg = 511.9 count (2.5ms)
#define PULSE_MIN 102  // ~0.5ms su 4096
#define PULSE_MAX 512  // ~2.5ms su 4096

class ServoDriver {
public:
    ServoDriver(uint8_t addr = 0x40);
    
    bool begin(int sda_pin, int scl_pin);
    
    // Muove un servo direttamente (senza PID)
    void setAngle(uint8_t channel, float angle);
    
    // Spegne tutti i motori (PWM 0)
    void sleep();
    void wake();

private:
    Adafruit_PWMServoDriver _pca;
    uint8_t _address;
    
    // Cache per evitare spam su seriale
    uint16_t _lastPulse[16];
};

#endif
