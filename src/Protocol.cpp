#include "Protocol.h"

#include <ArduinoJson.h>
#include <cmath>
#include <cstring>
#include <strings.h>

#include "Pwm.h"

namespace protocol {
namespace {

struct Name { const char* text; Cmd cmd; };
constexpr Name NAMES[] = {
    {"arm", Cmd::Arm},   {"release", Cmd::Release}, {"hold", Cmd::Hold},     {"stop", Cmd::Hold},
    {"home", Cmd::Home}, {"reset", Cmd::Home},      {"move", Cmd::Move},     {"pose", Cmd::Pose},
    {"track", Cmd::Track}, {"ik", Cmd::Ik},         {"lookat", Cmd::LookAt}, {"status", Cmd::Status},
    {"diag", Cmd::Diag}, {"bench", Cmd::Bench},
};

constexpr float MAX_COORD_MM = 100000.0f;  // 100 m: oltre e' di sicuro un errore di unita'

bool readFloat(JsonVariantConst v, float& out) {
    if (!v.is<float>()) return false;
    out = v.as<float>();
    return std::isfinite(out);
}

const char* readAngles(JsonVariantConst v, float* out) {
    JsonArrayConst a = v.as<JsonArrayConst>();
    if (a.isNull() || a.size() != arm::NUM_JOINTS) return "angles deve avere 5 numeri";
    for (int i = 0; i < arm::NUM_JOINTS; i++)
        if (!readFloat(a[i], out[i])) return "angles contiene un valore non numerico";
    return nullptr;
}

bool inLimits(int joint, float deg) { return deg >= arm::JOINTS[joint].minDeg && deg <= arm::JOINTS[joint].maxDeg; }

}  // namespace

const char* parse(const char* text, size_t len, Command& c) {
    c = Command();
    if (len > MAX_MESSAGE) return "messaggio troppo lungo";
    JsonDocument doc;
    if (deserializeJson(doc, text, len, DeserializationOption::NestingLimit(3))) return "JSON non valido";
    JsonObjectConst o = doc.as<JsonObjectConst>();
    if (o.isNull()) return "serve un oggetto JSON";

    JsonVariantConst req = o["req"];
    if (req.is<int32_t>()) {
        c.hasReq = true;
        c.req = req.as<int32_t>();
    }

    const char* name = o["cmd"].as<const char*>();
    if (!name) return "cmd mancante";
    for (const Name& n : NAMES)
        if (strcmp(name, n.text) == 0) c.cmd = n.cmd;
    if (c.cmd == Cmd::None) return "cmd sconosciuto";
    const char* token = o["token"].as<const char*>();
    if (token && strlen(token) <= MAX_TOKEN) strcpy(c.token, token);
    // I due comandi di sicurezza valgono anche se il resto del messaggio e' sbagliato.
    if (c.cmd == Cmd::Hold || c.cmd == Cmd::Release) return nullptr;

    if (!req.isNull() && !c.hasReq) return "req deve essere un intero";

    JsonVariantConst seen = o["seen"];
    c.hasSeen = seen.is<uint32_t>();
    if (!seen.isNull() && !c.hasSeen) return "seen deve essere un intero (uptime_ms)";
    if (c.hasSeen) c.seen = seen.as<uint32_t>();

    JsonVariantConst confirm = o["confirm"];
    if (!confirm.isNull() && !confirm.is<bool>()) return "confirm deve essere true o false";
    c.confirm = confirm.as<bool>();

    JsonVariantConst speed = o["speed"];
    if (!speed.isNull() && (!readFloat(speed, c.speed) || c.speed < MIN_SPEED || c.speed > 1.0f))
        return "speed deve stare tra 0.05 e 1";

    switch (c.cmd) {
        case Cmd::Move:
            if (!o["id"].is<int>()) return "id deve essere un intero";
            c.id = o["id"].as<int>();
            if (c.id < 0 || c.id >= arm::NUM_JOINTS) return "id deve stare tra 0 e 4";
            if (!readFloat(o["angle"], c.v[0])) return "angle deve essere un numero";
            if (!inLimits(c.id, c.v[0])) return "angolo fuori dai limiti del giunto";
            break;
        case Cmd::Bench:
            if (!o["id"].is<int>()) return "id deve essere un intero";
            c.id = o["id"].as<int>();
            if (c.id < 0 || c.id >= arm::NUM_JOINTS) return "id deve stare tra 0 e 4";
            if (o["us"].isNull()) break;
            if (!readFloat(o["us"], c.v[0])) return "us deve essere un numero";
            if (c.v[0] < pwm::BENCH_MIN_US || c.v[0] > pwm::BENCH_MAX_US) return "us deve stare tra 500 e 2500";
            break;
        case Cmd::Pose:
            if (const char* e = readAngles(o["angles"], c.v)) return e;
            for (int i = 0; i < arm::NUM_JOINTS; i++)
                if (!inLimits(i, c.v[i])) return "angolo fuori dai limiti del giunto";
            break;
        case Cmd::Track:
            if (const char* e = readAngles(o["angles"], c.v)) return e;
            // Un inseguimento che arriva a fondo corsa deve fermarsi li', non interrompersi.
            for (int i = 0; i < arm::NUM_JOINTS; i++)
                c.v[i] = std::fmin(std::fmax(c.v[i], arm::JOINTS[i].minDeg), arm::JOINTS[i].maxDeg);
            break;
        case Cmd::Ik:
        case Cmd::LookAt:
            if (!readFloat(o["x"], c.v[0]) || !readFloat(o["y"], c.v[1]) || !readFloat(o["z"], c.v[2]))
                return "x, y e z devono essere numeri";
            for (int i = 0; i < 3; i++)
                if (std::fabs(c.v[i]) > MAX_COORD_MM) return "coordinate fuori scala (mm)";
            break;
        default: break;
    }
    return nullptr;
}

bool tokenValid(const char* expected, const char* given) {
    const size_t n = strlen(expected), m = strlen(given);
    if (n == 0) return true;
    unsigned diff = n != m;
    for (size_t i = 0; i < n; i++) diff |= static_cast<unsigned char>(expected[i] ^ given[i < m ? i : m]);
    return diff == 0;
}

bool hostAllowed(const char* host, const char* ip, const char* name) {
    const char* colon = strrchr(host, ':');
    if (colon && strcmp(colon, ":80") != 0) return false;
    const size_t n = colon ? static_cast<size_t>(colon - host) : strlen(host);
    for (const char* allowed : {ip, name})
        if (n > 0 && strlen(allowed) == n && strncasecmp(host, allowed, n) == 0) return true;
    return false;
}

}  // namespace protocol
