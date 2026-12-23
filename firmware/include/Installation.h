#pragma once
// Tutto cio' che dipende da DOVE e COME e' montato il braccio. Con il montaggio a muro si cambia solo questo file.
#include "Kinematics.h"
#include "Workspace.h"

namespace site {

// ANCORA IL BANCO DI PROVA: braccio appoggiato su un piano, con accanto la scatola dell'elettronica.
// Muro, monitor e mensola vanno misurati e inseriti qui PRIMA di armare il braccio nella posizione definitiva.
// Il piano e' alla faccia d'appoggio della base, 53,5 mm sotto l'origine DH (coi piedini sarebbe 10 mm piu' giu').
constexpr float FLOOR_Z = -53.5f;
constexpr arm::Box OBSTACLES[] = {
    {{40.0f, -80.0f, -70.0f}, {210.0f, 80.0f, 0.0f}},
};

// Ingombro del braccio attorno alla linea dei giunti (mm): stima prudente dagli STL. Camera e cavi non sono compresi.
constexpr float LINK_RADIUS = 45.0f;

// Orientamento della base rispetto al mondo (z in alto): identita' = braccio appoggiato sul banco.
inline arm::Mount mount() { return arm::Mount(); }
inline arm::CameraConfig camera() { return arm::CameraConfig(); }

inline arm::Workspace workspace(float extraRadius = 0) {
    arm::Workspace ws;
    ws.setFloor(FLOOR_Z);
    for (const arm::Box& b : OBSTACLES) ws.addBox(b);
    ws.setLinkRadius(LINK_RADIUS + extraRadius);
    return ws;
}

}  // namespace site
