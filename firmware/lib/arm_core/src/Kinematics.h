#pragma once
// Cinematica diretta, inversa e "guarda li'". C++ puro, nessuna allocazione dinamica.
#include "ArmConfig.h"

namespace arm {

struct Vec3 { float x = 0, y = 0, z = 0; };

struct Pose {
    Vec3 joint[NUM_JOINTS + 1];  // origine base + origine di ogni frame DH (l'ultimo e' l'end effector)
    Vec3 axis[NUM_JOINTS];       // asse di rotazione di ciascun giunto, in frame base
    Vec3 ex, ey, ez;             // assi dell'ultimo frame, in frame base
};

void forward(const float* deg, Pose& out);

// Montaggio: come il frame della base sta nel frame "mondo" (z in alto). Righe = matrice R mondo<-base.
struct Mount {
    float R[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    Vec3 t;
    Vec3 toWorld(const Vec3& p) const;
    Vec3 toBase(const Vec3& p) const;          // punto
    Vec3 dirToWorld(const Vec3& v) const;
    Vec3 dirToBase(const Vec3& v) const;       // direzione
};

// Camera sull'ultimo frame DH: l'asse ottico e' ex, l'alto dell'immagine e' upSign * ez.
// Ipotesi finche' la camera non e' montata: tutto il resto dipende solo da questa struct.
struct CameraConfig { float upSign = 1.0f; };

enum class IkStatus { Ok, InvalidInput, Collision, NoConvergence };
const char* toString(IkStatus s);

struct IkResult {
    IkStatus status = IkStatus::NoConvergence;
    float deg[NUM_JOINTS] = {0};
    float posErrMm = 0;      // solo inverse()
    float aimErrDeg = 0;     // solo lookAt()
    float rollErrDeg = 0;    // solo lookAt(): inclinazione residua dell'orizzonte
    int iterations = 0;
};

class Workspace;

// Porta l'end effector in target (frame base). Seme = posa corrente, poi alcuni semi di riserva deterministici.
IkResult inverse(const Vec3& target, const float* seedDeg, const Workspace& ws, float tolMm = 2.0f);

// Punta la camera verso point (frame base). upBase = direzione "alto" del mondo nel frame base.
// Priorita': 1) puntamento 2) orizzonte dritto 3) restare vicino a preferredDeg.
IkResult lookAt(const Vec3& point, const Vec3& upBase, const float* seedDeg, const float* preferredDeg,
                const Workspace& ws, const CameraConfig& cam = CameraConfig(), float tolDeg = 1.0f);

}  // namespace arm
