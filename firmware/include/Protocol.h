#pragma once
// Parser dei comandi (vedi docs/protocol.md). Dipende solo da ArduinoJson: si prova anche su PC.
#include <cstddef>
#include <cstdint>
#include "ArmConfig.h"

namespace protocol {

constexpr size_t MAX_MESSAGE = 512;
constexpr float MIN_SPEED = 0.05f;
constexpr size_t MAX_TOKEN = 64;

enum class Cmd : uint8_t { None, Arm, Release, Hold, Home, Move, Pose, Track, Ik, LookAt, Bench, Status, Diag };

struct Command {
    Cmd cmd = Cmd::None;
    bool hasReq = false;
    int32_t req = 0;
    int id = 0;                          // move, bench
    float v[arm::NUM_JOINTS] = {0};      // move: v[0]; bench: v[0] = us, 0 = posa di riposo; pose/track: angoli; ik/lookat: x y z
    float speed = 1.0f;
    bool confirm = false;                // arm: il braccio e' gia' nella posa indicata; bench: si puo' accendere
    bool hasSeen = false;
    uint32_t seen = 0;                   // uptime_ms dell'ultimo stato visto da chi comanda
    char token[MAX_TOKEN + 1] = "";
};

// Ritorna nullptr se il comando e' valido, altrimenti il motivo (ASCII, senza virgolette).
// cmd.req e' valorizzato anche in caso di errore, se era leggibile.
const char* parse(const char* text, size_t len, Command& cmd);

// Confronto a tempo costante. Un token atteso vuoto disattiva il controllo.
bool tokenValid(const char* expected, const char* given);

// L'intestazione Host deve essere l'IP o il nome del braccio: ferma i siti che si fanno risolvere sul suo indirizzo.
bool hostAllowed(const char* host, const char* ip, const char* name);

}  // namespace protocol
