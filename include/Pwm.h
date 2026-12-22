#pragma once
// Conversioni angolo -> impulso -> conteggio del PCA9685. C++ puro.
#include <cstdint>
#include "ArmConfig.h"

namespace pwm {

constexpr float SERVO_HZ = 50.0f;
// Oscillatore interno del PCA9685: 25 MHz nominali, come nel codice STM32 con cui sono stati misurati DH e scale.
// Il primo codice ESP32 usava 27 MHz: impulsi ~7% piu' lunghi, e a 180 gradi J1 restava molle (provato il 2026-12-23:
// molle a 2500 us "di allora", duro a 2440, cioe' 2635 di adesso). Cambiarlo sposta tutti gli angoli.
constexpr float OSC_HZ = 25000000.0f;

constexpr uint8_t prescaleFor(float oscHz, float hz) { return static_cast<uint8_t>(oscHz / (4096.0f * hz) - 1.0f + 0.5f); }
constexpr uint8_t PRESCALE = prescaleFor(OSC_HZ, SERVO_HZ);
static_assert(PRESCALE >= 3, "prescale fuori dai limiti del chip");

// Prova di un servo da solo (comando bench), per trovarne i fine corsa veri. Impulsi nominali: valgono se OSC_HZ e' giusto.
constexpr float BENCH_MIN_US = 500.0f, BENCH_MAX_US = 2500.0f;
constexpr float BENCH_STEP_US = 100.0f;    // passo massimo per comando
constexpr float BENCH_US_PER_S = 300.0f;   // rampa: circa 27 gradi/s

constexpr float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Il trim non puo' mai spingere l'impulso oltre gli estremi del servo.
constexpr float angleToUs(const arm::JointConfig& j, float deg) {
    return clampf(j.pulseMinUs + (clampf(deg, j.minDeg, j.maxDeg) + j.trimDeg) / 180.0f * (j.pulseMaxUs - j.pulseMinUs),
                  j.pulseMinUs, j.pulseMaxUs);
}

// Dove si accende un servo in prova: la sua posa di riposo, cosi' il braccio resta nella forma prevista.
constexpr float benchStartUs(const arm::JointConfig& j) {
    return static_cast<float>(static_cast<int>(angleToUs(j, j.restDeg) + 0.5f));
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
