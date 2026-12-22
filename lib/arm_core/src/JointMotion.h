#pragma once
// Generatore di traiettoria per un giunto: insegue un target anche mobile con velocita' e accelerazione limitate.
// Sostituisce il vecchio "PID": senza encoder non c'e' errore reale da correggere, solo un comando da rendere morbido.
namespace arm {

class JointMotion {
public:
    void configure(float minDeg, float maxDeg, float maxVel, float maxAcc);
    void reset(float positionDeg);         // posizione nota, velocita' zero, target = posizione
    bool setTarget(float deg);             // satura ai limiti; false (e nessuna modifica) se non finito
    void setScale(float velScale, float accScale); // (0,1]: per sincronizzare i giunti o rallentare
    void hold();                           // frena con maxAcc piena e si ferma, senza tornare indietro
    void holdWith(float decel);            // come hold(), ma con una decelerazione scelta (satura a maxAcc)
    float step(float dt);                  // avanza e ritorna la nuova posizione
    float position() const { return pos_; }
    float velocity() const { return vel_; }
    float target() const { return target_; }
    bool settled() const;                  // sul target e fermo
    float maxVel() const { return maxVel_; }
    float maxAcc() const { return maxAcc_; }
    // Durata di uno spostamento da fermo a fermo coi limiti pieni (trapezio o triangolo)
    static float duration(float distance, float maxVel, float maxAcc);

private:
    float min_ = 0, max_ = 180, maxVel_ = 60, maxAcc_ = 120, velScale_ = 1, accScale_ = 1;
    float pos_ = 0, vel_ = 0, target_ = 0;
    bool holding_ = false;
    float holdAcc_ = 0;
};

// Sceglie le scale perche' tutti i giunti arrivino insieme al piu' lento. speed in (0,1] rallenta tutto.
// Se i giunti si stanno gia' muovendo la sincronia e' approssimata; i limiti valgono comunque sempre.
void synchronize(JointMotion* joints, int n, const float* targets, float speed);

// Frena tutti i giunti nello stesso tempo T = max(|v|/maxAcc): il rapporto fra le velocita' resta costante, quindi il
// braccio si ferma lungo la retta che stava percorrendo invece di uscirne. Un giunto frena piu' forte (mai oltre
// maxAcc) solo se altrimenti supererebbe un limite di posizione.
void holdTogether(JointMotion* joints, int n);

}  // namespace arm
