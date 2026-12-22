#pragma once
// Parametri fisici del braccio e limiti di moto. C++ puro (niente Arduino): lo usano firmware e test su PC.
// Unita': mm, gradi per gli angoli servo, radianti solo dentro la cinematica.
#include <cstddef>

namespace arm {

constexpr int NUM_JOINTS = 5;
constexpr float CONTROL_DT = 0.02f;  // 50 Hz: un aggiornamento per frame PWM dei servo

struct JointConfig {
    // Denavit-Hartenberg standard: theta = rad(angolo * scale) - theta0
    float a, alpha, d, theta0, scale;
    // Servo
    int channel;             // canale PCA9685
    float pulseMinUs;        // impulso a 0 gradi
    float pulseMaxUs;        // impulso a 180 gradi
    float trimDeg;           // correzione di montaggio, sommata solo in uscita
    float minDeg, maxDeg;    // limiti software
    float restDeg;           // posa di riposo
    // Moto (profilo a velocita' e accelerazione limitate)
    float maxVel;            // gradi/s
    float maxAcc;            // gradi/s^2
};

constexpr float DEG = 0.01745329252f;

// Origine DH: sull'albero del servo di base, 53,5 mm sopra la faccia d'appoggio (63,5 mm coi piedini).
// DH e pose: dal codice originale (kinematics.py / Kinematics.cpp).
// Impulsi 500-2500 us: dal codice originale. Limiti 0-180: NON ancora misurati sul braccio reale.
// Spalla e gomito piu' lenti: portano il peso (stessa scelta del tuning STM32, MAX_STEP 0.6 e 0.8).
constexpr JointConfig JOINTS[NUM_JOINTS] = {
    //  a       alpha      d       theta0     scale   ch  us min  us max  trim min  max   rest  vel  acc
    {-17.2f, -90 * DEG,  56.5f,  90 * DEG, 1.0f,    7, 500.f, 2500.f, 0.f, 0.f, 180.f,  90.f, 60.f, 120.f},
    {120.0f,   0.0f,      0.0f, 207 * DEG, 1.135f,  0, 500.f, 2500.f, 0.f, 0.f, 180.f, 180.f, 35.f,  70.f},
    { 40.0f,  90 * DEG,   0.0f,  90 * DEG, 1.0f,    1, 500.f, 2500.f, 0.f, 0.f, 180.f,  10.f, 45.f,  90.f},
    {  0.0f,  90 * DEG, 165.0f,  90 * DEG, 1.0f,    2, 500.f, 2500.f, 0.f, 0.f, 180.f,  90.f, 90.f, 200.f},
    { 38.0f,   0.0f,      0.0f,  -7 * DEG, 1.0f,    3, 500.f, 2500.f, 0.f, 0.f, 180.f,  90.f, 90.f, 200.f},
};

}  // namespace arm
