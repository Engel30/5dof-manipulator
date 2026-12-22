#pragma once
// Conversioni angolo -> impulso -> conteggio del PCA9685. C++ puro.
#include <cstdint>
#include "ArmConfig.h"

namespace pwm {

constexpr float SERVO_HZ = 50.0f;
// L'oscillatore interno e' nominalmente 25 MHz ma varia da chip a chip. 27 MHz e' il valore usato finora su
// questo braccio: cambiarlo sposta tutti gli angoli. Si misura con un oscilloscopio (o un secondo ESP).
constexpr float OSC_HZ = 27000000.0f;

constexpr uint8_t prescaleFor(float oscHz, float hz) { return static_cast<uint8_t>(oscHz / (4096.0f * hz) - 1.0f + 0.5f); }
constexpr uint8_t PRESCALE = prescaleFor(OSC_HZ, SERVO_HZ);
static_assert(PRESCALE >= 3, "prescale fuori dai limiti del chip");

constexpr float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Il trim non puo' mai spingere l'impulso oltre gli estremi del servo.
constexpr float angleToUs(const arm::JointConfig& j, float deg) {
    return clampf(j.pulseMinUs + (clampf(deg, j.minDeg, j.maxDeg) + j.trimDeg) / 180.0f * (j.pulseMaxUs - j.pulseMinUs),
                  j.pulseMinUs, j.pulseMaxUs);
}

// Usa il periodo effettivo (prescale intero), non i 20 ms nominali.
constexpr uint16_t usToCount(float us) {
    return static_cast<uint16_t>(us * 1e-6f * OSC_HZ / (PRESCALE + 1) + 0.5f);
}

// Inversa di usToCount(angleToUs()): serve a riprendere una posa letta dal chip. Non satura ai limiti.
constexpr float countToAngle(const arm::JointConfig& j, uint16_t count) {
    const float us = count * (PRESCALE + 1) * 1e6f / OSC_HZ;
    return (us - j.pulseMinUs) / (j.pulseMaxUs - j.pulseMinUs) * 180.0f - j.trimDeg;
}

}  // namespace pwm
