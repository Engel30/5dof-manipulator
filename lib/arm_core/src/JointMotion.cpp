#include "JointMotion.h"

#include <algorithm>
#include <cmath>

namespace arm {

namespace {

// Dopo uno stallo del loop si riprende da dove si era: un dt enorme farebbe saltare il servo.
constexpr float MAX_STEP_DT = 0.05f;
// Sotto questa distanza il servo non distingue nulla, e i float vicino a 180 iniziano a non bastare.
constexpr float SNAP_DEG = 2e-4f;
// Minimi delle scale: piu' in basso l'avanzamento per passo sparirebbe nell'arrotondamento.
constexpr float MIN_VEL_SCALE = 1e-4f, MIN_ACC_SCALE = 1e-5f;

float clamp(float v, float lo, float hi) { return std::max(lo, std::min(hi, v)); }

// Velocita' massima per questo passo che permette ancora di fermarsi in `distance` togliendo acc*dt a ogni passo.
// E' la versione a tempo discreto di sqrt(2*a*d): quella continua arriva lunga e poi vibra sul target.
// Con u = v/(a*dt) e x = d/(a*dt^2), lo spazio di arresto e' u + (u-1) + ... = (n+1)u - n(n+1)/2, n = floor(u).
float stoppableSpeed(float distance, float acc, float dt) {
    if (distance <= 0) return 0;
    const float x = distance / (acc * dt * dt);
    const float n = std::floor((std::sqrt(1.0f + 8.0f * x) - 1.0f) * 0.5f);
    return (x / (n + 1.0f) + n * 0.5f) * acc * dt;
}

}  // namespace

void JointMotion::configure(float minDeg, float maxDeg, float maxVel, float maxAcc) {
    min_ = minDeg;
    max_ = maxDeg;
    maxVel_ = maxVel;
    maxAcc_ = maxAcc;
    velScale_ = accScale_ = 1;
    reset(pos_);
}

void JointMotion::reset(float positionDeg) {
    if (!std::isfinite(positionDeg)) return;
    pos_ = target_ = clamp(positionDeg, min_, max_);
    vel_ = 0;
    holding_ = false;
}

bool JointMotion::setTarget(float deg) {
    if (!std::isfinite(deg)) return false;
    target_ = clamp(deg, min_, max_);
    holding_ = false;
    return true;
}

void JointMotion::setScale(float velScale, float accScale) {
    if (!std::isfinite(velScale) || !std::isfinite(accScale)) return;
    velScale_ = clamp(velScale, MIN_VEL_SCALE, 1.0f);
    accScale_ = clamp(accScale, MIN_ACC_SCALE, 1.0f);
}

void JointMotion::hold() { holdWith(maxAcc_); }

void JointMotion::holdWith(float decel) {
    if (!(decel > 0)) decel = maxAcc_;  // anche NaN: nel dubbio si frena forte
    holding_ = true;
    holdAcc_ = std::min(decel, maxAcc_);
    // Stima per chi legge target(); quello esatto si fissa quando il giunto e' fermo.
    target_ = clamp(pos_ + vel_ * std::fabs(vel_) / (2.0f * holdAcc_), min_, max_);
}

// Un solo criterio: `cap` e' la velocita' ammessa adesso verso il target. Sotto si accelera con l'accelerazione
// scalata; sopra (scale ridotte in corsa, target spostato o alle spalle) si frena con quella piena.
// Il target sta sempre nei limiti di posizione, quindi chi puo' fermarsi sul target puo' fermarsi prima dei limiti.
float JointMotion::step(float dt) {
    if (!std::isfinite(dt) || dt <= 0) return pos_;
    dt = std::min(dt, MAX_STEP_DT);

    const float error = target_ - pos_;
    const float dir = vel_ != 0 ? std::copysign(1.0f, vel_) : std::copysign(1.0f, error);
    const float acc = maxAcc_ * accScale_;
    float speed = std::fabs(vel_);
    float cap;
    if (holding_) {
        // Frenata dolce, ma mai cosi' dolce da non fermarsi prima del limite di posizione
        const float room = dir > 0 ? max_ - pos_ : pos_ - min_;
        cap = std::min(std::max(0.0f, speed - holdAcc_ * dt), stoppableSpeed(room, maxAcc_, dt));
    } else {
        cap = std::min(maxVel_ * velScale_, stoppableSpeed(dir * error, acc, dt));
    }

    if (speed > cap) speed = std::max(cap, speed - maxAcc_ * dt);
    else speed = std::min(cap, speed + acc * dt);

    vel_ = dir * speed;
    pos_ += vel_ * dt;
    // Rete di sicurezza per arrotondamenti e dt irregolare. vel_ non si azzera qui: la smaltisce la frenata normale,
    // altrimenti il passo dopo potrebbe ripartire nell'altro verso con un salto doppio.
    pos_ = clamp(pos_, min_, max_);

    if (holding_) {
        if (vel_ == 0) {
            target_ = pos_;
            holding_ = false;
        }
    } else if (std::fabs(target_ - pos_) < SNAP_DEG && std::fabs(vel_) <= maxAcc_ * dt) {
        // La velocita' residua si azzera al passo dopo: dichiararla gia' nulla permetterebbe un'inversione troppo brusca
        pos_ = target_;
    }
    return pos_;
}

bool JointMotion::settled() const { return !holding_ && vel_ == 0 && pos_ == target_; }

float JointMotion::duration(float distance, float maxVel, float maxAcc) {
    const float d = std::fabs(distance);
    if (d * maxAcc >= maxVel * maxVel) return d / maxVel + maxVel / maxAcc;
    return 2.0f * std::sqrt(d / maxAcc);
}

// Tutti i giunti seguono lo stesso profilo normalizzato s(t) in [0,1], limitato dal giunto piu' stretto.
// Cosi' oltre ad arrivare insieme percorrono una retta nello spazio dei giunti: la stessa che controlla
// Workspace::pathBlocked. Pareggiare solo le durate non basterebbe (trapezi e triangoli hanno forme diverse).
void synchronize(JointMotion* joints, int n, const float* targets, float speed) {
    if (!std::isfinite(speed)) return;
    speed = clamp(speed, 0.01f, 1.0f);

    // Un giunto in corsa va prima fermato: conta anche la strada dal punto di arresto al target.
    auto travel = [](const JointMotion& j) {
        const float stop = j.position() + j.velocity() * std::fabs(j.velocity()) / (2.0f * j.maxAcc());
        return std::max(std::fabs(j.target() - j.position()), std::fabs(j.target() - stop));
    };

    float sVel = INFINITY, sAcc = INFINITY;  // limiti di s(t), 1/s e 1/s^2
    for (int i = 0; i < n; i++) {
        joints[i].setTarget(targets[i]);
        const float d = travel(joints[i]);
        if (d < SNAP_DEG) continue;
        sVel = std::min(sVel, joints[i].maxVel() / d);
        sAcc = std::min(sAcc, joints[i].maxAcc() / d);
    }
    for (int i = 0; i < n; i++) {
        const float d = travel(joints[i]);
        if (d < SNAP_DEG) joints[i].setScale(speed, speed * speed);
        else joints[i].setScale(d * sVel * speed / joints[i].maxVel(), d * sAcc * speed * speed / joints[i].maxAcc());
    }
}

void holdTogether(JointMotion* joints, int n) {
    float T = 0;
    for (int i = 0; i < n; i++) T = std::max(T, std::fabs(joints[i].velocity()) / joints[i].maxAcc());
    for (int i = 0; i < n; i++) {
        const float v = std::fabs(joints[i].velocity());
        if (v > 0) joints[i].holdWith(v / T);
        else joints[i].hold();
    }
}

}  // namespace arm
