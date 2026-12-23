#pragma once
// Dal testo JSON all'azione: valida, calcola IK e percorsi in un task dedicato, passa gli ordini al Controller.
#include <cstddef>
#include <cstdint>
#include <functional>

#include "Controller.h"
#include "Kinematics.h"
#include "Protocol.h"
#include "Workspace.h"

// Chi ha mandato il messaggio: 0 = seriale, altrimenti id del client WebSocket
using Origin = uint32_t;
constexpr Origin ORIGIN_SERIAL = 0;

// Cio' che resta in NVS. "moving" si scrive prima di un moto e si toglie a braccio fermo: se all'avvio e' ancora vero,
// la corrente e' mancata a meta' strada e gli angoli non valgono.
struct StoredPose {
    float deg[arm::NUM_JOINTS] = {0};
    bool moving = false;
    bool valid = false;
};

class Commander {
public:
    using Sender = std::function<void(Origin, const char*, size_t)>;

    static constexpr size_t STATUS_MAX = 800;

    // stored: cio' che c'e' in NVS, per non riscriverlo identico. token: vuoto = nessun controllo
    void begin(Controller& controller, const StoredPose& stored, const char* token, Sender sender);

    // Chiamabile da qualunque task: non calcola e non aspetta. hold e release agiscono subito, qui dentro.
    void receive(const char* text, size_t len, Origin from);

    // Scrive lo stato in out (terminato da zero) e ne ritorna la lunghezza.
    size_t statusJson(char* out, size_t size, const protocol::Command* request = nullptr);

    static StoredPose loadPose();

private:
    friend struct FirmwareTest;

    struct Job {
        protocol::Command cmd;
        Origin from;
        uint32_t epoch;
        uint32_t receivedAt;
        uint32_t releaseTicket;
    };

    static void taskEntry(void* self);
    void run();
    void process(Job& job);
    const char* execute(const Job& job, char* extra, size_t extraSize);
    const char* executeArm(const Job& job, char* extra, size_t extraSize);
    const char* executeBench(const Job& job, char* extra, size_t extraSize);
    const char* executeMotion(const Job& job, char* extra, size_t extraSize);
    const char* solve(const protocol::Command& c, const float* now, float* target, char* extra, size_t extraSize) const;
    bool trajectoryBlocked(const Snapshot& s, const Order& o) const;
    bool post(Order& o, OrderResult& result);
    void skipOldTracks(Job& job);
    void ackRelease(const Job& job);
    Snapshot settledSnapshot();
    void ack(const Job& job, const char* error, const char* extra = "");
    void sendDiagnostics();
    void savePoseIfIdle();
    bool store(const float* deg, bool moving);

    Controller* ctl_ = nullptr;
    Sender send_;
    QueueHandle_t jobs_ = nullptr;
    const char* token_ = "";
    arm::Workspace workspace_;
    arm::Workspace solverWorkspace_;  // un filo piu' stretta: le pose trovate restano verificabili
    uint32_t seq_ = 0, lastTrackAt_ = 0;
    uint32_t trackEpoch_ = 0;  // epoch in cui e' nato il flusso di track accettato
    bool diagPending_ = false;
    Job diagJob_{};

    StoredPose stored_;
    float stillPose_[arm::NUM_JOINTS] = {0};
    uint32_t stillSince_ = 0, poseCheckAt_ = 0;
};
