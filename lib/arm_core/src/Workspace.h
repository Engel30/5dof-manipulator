#pragma once
// Volumi vietati, nel frame della base. Controlla i link interi (non solo i giunti) e il percorso.
#include "Kinematics.h"

namespace arm {

struct Box { Vec3 min, max; };

class Workspace {
public:
    static constexpr int MAX_BOXES = 8;
    // Default: il vecchio banco (pavimento a z=-70 e scatola dell'elettronica). Da rifare per il muro.
    static Workspace bench();
    void setFloor(float z) { floorZ_ = z; }
    bool addBox(const Box& b);
    // Raggio del braccio attorno alla linea dei giunti (mm)
    void setLinkRadius(float r) { radius_ = r; }

    bool pointBlocked(const Vec3& p, float margin = 0) const;
    // Link dalla spalla in poi: il primo tratto (base) e' fisso e viene escluso
    bool poseBlocked(const Pose& pose) const;
    bool poseBlocked(const float* deg) const;
    // Distanza minima del braccio dagli ostacoli meno il raggio dei link (mm). Negativa = profondita' di penetrazione,
    // cioe' lo spostamento minimo che lo libererebbe. Angoli non finiti: -infinito.
    float clearance(const float* deg) const;
    // Percorso lineare nei giunti: vero se tocca un ostacolo, anche fra un campione e l'altro. Se la partenza e' gia'
    // bloccata passa solo cio' che ne esce senza andare piu' a fondo e senza toccare altri ostacoli.
    // L'arrivo deve essere libero. Strisciare a lungo a meno di qualche mm da un ostacolo puo' risultare bloccato.
    bool pathBlocked(const float* fromDeg, const float* toDeg) const;

private:
    static constexpr int MAX_OBSTACLES = MAX_BOXES + 1;  // box + pavimento
    void clearances(const Pose& pose, float* out) const; // una per ostacolo: prima il pavimento, poi i box
    float floorZ_ = -1e6f, radius_ = 0;
    Box boxes_[MAX_BOXES];
    int count_ = 0;
};

// Numero di intervalli uguali in cui dividere il percorso perche' nessun punto del braccio si sposti piu' di
// maxStepMm fra un campione e il successivo (stima per eccesso, dai parametri DH). Almeno 1.
int pathSamples(const float* fromDeg, const float* toDeg, float maxStepMm = 10.0f);

}  // namespace arm
