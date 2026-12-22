#include "Commander.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include <WiFi.h>

#include <cmath>
#include <cstring>

#include "Installation.h"
#include "Pwm.h"

using arm::NUM_JOINTS;
using protocol::Cmd;

namespace {
constexpr uint32_t TRACK_GAP_MS = 1000;   // pausa che distingue un flusso nuovo da quello fermato con hold
constexpr uint32_t MAX_AGE_MS = 2000;     // comandi piu' vecchi di cosi' non si eseguono
// Braccio fermo da tanto prima di scrivere in flash. Ogni serie di gesti costa due scritture: con almeno 30 s fra una e
// l'altra la flash regge anni anche muovendosi tutto il giorno.
constexpr uint32_t SAVE_AFTER_MS = 30000;
constexpr float SAVE_DELTA_DEG = 0.5f;
constexpr float STEP_MM = 5.0f;           // passo della verifica vicino agli ostacoli

struct PoseRecord {  // formato in NVS
    float deg[NUM_JOINTS];
    uint32_t moving;
};

const char* resetReason() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: return "accensione";
        case ESP_RST_SW: return "software";
        case ESP_RST_PANIC: return "crash";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT: return "watchdog";
        case ESP_RST_BROWNOUT: return "calo di tensione";
        case ESP_RST_USB: return "usb";
        default: return "altro";
    }
}

// Le combinazioni restano indizi: il testo dice "probabile" apposta.
String diagnosis(const Diagnostics& d, uint8_t address) {
    bool pca = false;
    for (int i = 0; i < d.foundCount; i++) pca = pca || d.found[i] == address;
    if (pca && d.mode1Ok && d.prescaleOk) return "PCA9685 presente e leggibile. I 5 V dei servo non si possono verificare da qui.";
    if (pca) return "Qualcosa risponde all'indirizzo del PCA9685 ma i registri non si leggono: probabile disturbo o cavo incerto.";
    if (!d.sdaHigh || !d.sclHigh) {
        const char* lines = !d.sdaHigh && !d.sclHigh ? "SDA e SCL basse" : !d.sdaHigh ? "SDA bassa" : "SCL bassa";
        return String(lines) + " a riposo: probabile modulo collegato ma senza 3,3 V su VCC, oppure un corto verso GND.";
    }
    if (d.foundCount > 0) return "Rispondono altri indirizzi ma non quello del PCA9685: controlla i ponticelli A0-A5.";
    const Pca9685::LineTest& t = d.liveTest.done ? d.liveTest : d.bootTest;
    String text = d.liveTest.done ? "" : "(pull-up misurati solo all'avvio) ";
    if (t.sda && t.scl)
        text += "Pull-up esterni presenti su entrambe le linee, ma nessuno risponde: VCC probabilmente arriva; possibile "
                "SDA/SCL scambiati, GND non in comune o chip guasto.";
    else if (!t.sda && !t.scl)
        text += "Nessun pull-up esterno rilevato: probabile modulo scollegato o senza 3,3 V su VCC (i 5 V dei servo non bastano).";
    else
        text += String("Pull-up esterno solo su ") + (t.sda ? "SDA" : "SCL") + ": probabile filo " + (t.sda ? "SCL" : "SDA") + " staccato.";
    return text;
}

double round1(float v) { return std::round(static_cast<double>(v) * 10.0) / 10.0; }

}  // namespace

// ---------------------------------------------------------------- posa salvata

StoredPose Commander::loadPose() {
    StoredPose out;
    PoseRecord record;
    Preferences prefs;
    if (prefs.begin("braccio", true)) {
        out.valid = prefs.getBytesLength("posa2") == sizeof(record) &&
                    prefs.getBytes("posa2", &record, sizeof(record)) == sizeof(record);
        prefs.end();
    }
    for (int i = 0; out.valid && i < NUM_JOINTS; i++)
        out.valid = std::isfinite(record.deg[i]) && record.deg[i] >= arm::JOINTS[i].minDeg &&
                    record.deg[i] <= arm::JOINTS[i].maxDeg;
    out.moving = out.valid && record.moving != 0;
    // Senza una posa affidabile si propone quella di riposo: facile da trovare a mano
    for (int i = 0; i < NUM_JOINTS; i++) out.deg[i] = out.valid && !out.moving ? record.deg[i] : arm::JOINTS[i].restDeg;
    return out;
}

bool Commander::store(const float* deg, bool moving) {
    PoseRecord record;
    memcpy(record.deg, deg, sizeof(record.deg));
    record.moving = moving;
    Preferences prefs;
    if (!prefs.begin("braccio", false)) return false;
    const bool ok = prefs.putBytes("posa2", &record, sizeof(record)) == sizeof(record);
    prefs.end();
    if (!ok) return false;
    memcpy(stored_.deg, deg, sizeof(stored_.deg));
    stored_.moving = moving;
    stored_.valid = true;
    return true;
}

void Commander::savePoseIfIdle() {
    const uint32_t now = millis();
    if (now - poseCheckAt_ < 250) return;
    poseCheckAt_ = now;
    const Snapshot s = ctl_->snapshot();
    if ((s.moving && !s.sim) || memcmp(stillPose_, s.hardware, sizeof(stillPose_)) != 0) {
        memcpy(stillPose_, s.hardware, sizeof(stillPose_));
        stillSince_ = now;
        return;
    }
    if (now - stillSince_ < SAVE_AFTER_MS) return;
    stillSince_ = now;  // se la scrittura fallisce si ritenta con calma
    bool changed = stored_.moving;
    for (int i = 0; i < NUM_JOINTS; i++) changed = changed || std::fabs(s.hardware[i] - stored_.deg[i]) > SAVE_DELTA_DEG;
    if (changed) store(s.hardware, false);
}

// ---------------------------------------------------------------- ricezione

void Commander::begin(Controller& controller, const StoredPose& stored, const char* token, Sender sender) {
    ctl_ = &controller;
    send_ = sender;
    token_ = token;
    workspace_ = site::workspace();
    solverWorkspace_ = site::workspace(STEP_MM);
    stored_ = stored;
    memcpy(stillPose_, stored.deg, sizeof(stillPose_));
    stillSince_ = millis();
    lastTrackAt_ = millis() - TRACK_GAP_MS;
    jobs_ = xQueueCreate(24, sizeof(Job));
    // Core 1 come il controllo, che ha la precedenza; sopra loop() cosi' lo stato non rallenta i calcoli
    xTaskCreatePinnedToCore(taskEntry, "comandi", 12288, this, 2, nullptr, 1);
}

void Commander::receive(const char* text, size_t len, Origin from) {
    Job job{protocol::Command(), from, 0, millis(), 0};
    job.epoch = ctl_->epoch();  // prima del parsing: un hold che arriva da qui in poi annulla questo comando
    const char* error = protocol::parse(text, len, job.cmd);
    const Cmd cmd = job.cmd.cmd;
    if (error) {
        ack(job, error);
        return;
    }
    if (cmd == Cmd::Hold) {
        ctl_->requestHold();
        ack(job, nullptr);
        return;
    }
    if (cmd == Cmd::Status) {
        char buffer[STATUS_MAX];
        const size_t n = statusJson(buffer, sizeof(buffer), &job.cmd);
        send_(from, buffer, n);
        return;
    }
    if (cmd != Cmd::Diag && !protocol::tokenValid(token_, job.cmd.token)) {
        ack(job, "token mancante o errato", ",\"auth_required\":true");
        return;
    }
    memset(job.cmd.token, 0, sizeof(job.cmd.token));
    if (cmd == Cmd::Release) {
        // Agisce subito; il worker aspetta solo l'esito, per rispondere il vero
        job.releaseTicket = ctl_->requestRelease();
        if (xQueueSend(jobs_, &job, 0) != pdTRUE) ack(job, nullptr, ",\"pending\":true");
        return;
    }
    // Un comando rimasto bloccato in una connessione incerta non deve partire quando nessuno se lo aspetta piu'.
    // La differenza senza segno copre anche un seen "futuro", cioe' di prima di un riavvio.
    if (cmd != Cmd::Diag && job.cmd.hasSeen && job.receivedAt - job.cmd.seen > MAX_AGE_MS) {
        ack(job, "comando vecchio: chi lo ha mandato non vede lo stato da piu' di 2 s");
        return;
    }
    if (xQueueSend(jobs_, &job, 0) != pdTRUE) ack(job, "troppi comandi in attesa");
}

void Commander::ack(const Job& job, const char* error, const char* extra) {
    char req[24] = "";
    if (job.cmd.hasReq) snprintf(req, sizeof(req), "\"req\":%ld,", static_cast<long>(job.cmd.req));
    char out[512];
    const int n = error ? snprintf(out, sizeof(out), "{\"type\":\"ack\",%s\"ok\":false,\"error\":\"%s\"%s}", req, error, extra)
                        : snprintf(out, sizeof(out), "{\"type\":\"ack\",%s\"ok\":true%s}", req, extra);
    if (n > 0 && n < static_cast<int>(sizeof(out))) send_(job.from, out, n);
}

size_t Commander::statusJson(char* out, size_t size, const protocol::Command* request) {
    const Snapshot s = ctl_->snapshot();
    float deg[NUM_JOINTS], target[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) {
        deg[i] = s.joints[i].position();
        target[i] = s.joints[i].target();
    }
    arm::Pose pose;
    arm::forward(deg, pose);
    const arm::Vec3& ee = pose.joint[NUM_JOINTS];
    char req[24] = "";
    if (request && request->hasReq) snprintf(req, sizeof(req), "\"req\":%ld,", static_cast<long>(request->req));
    char bench[48] = "null";
    if (s.benchJoint >= 0) snprintf(bench, sizeof(bench), "{\"id\":%d,\"us\":%.0f}", s.benchJoint, s.benchUs);
    const int n = snprintf(
        out, size,
        "{\"type\":\"status\",%s\"state\":\"%s\",\"fault\":\"%s\",\"driver\":%s,\"sim\":%s,\"moving\":%s,\"powered\":%d,"
        "\"bench\":%s,\"pose_known\":%s,\"warning\":\"%s\",\"auth\":%s,"
        "\"angles\":[%.1f,%.1f,%.1f,%.1f,%.1f],\"target\":[%.1f,%.1f,%.1f,%.1f,%.1f],"
        "\"pos\":{\"x\":%.1f,\"y\":%.1f,\"z\":%.1f},\"uptime\":%lu,\"uptime_ms\":%lu}",
        req, toString(s.state), s.fault, s.driver ? "true" : "false", s.sim ? "true" : "false", s.moving ? "true" : "false",
        s.powered, bench, s.poseKnown ? "true" : "false", s.warning, *token_ ? "true" : "false", deg[0], deg[1], deg[2], deg[3], deg[4], target[0], target[1], target[2], target[3], target[4], ee.x, ee.y,
        ee.z, static_cast<unsigned long>(esp_timer_get_time() / 1000000), static_cast<unsigned long>(millis()));
    return n > 0 && n < static_cast<int>(size) ? n : 0;
}

// ---------------------------------------------------------------- task dei calcoli

void Commander::taskEntry(void* self) { static_cast<Commander*>(self)->run(); }

void Commander::run() {
    Job job;
    for (;;) {
        if (xQueueReceive(jobs_, &job, pdMS_TO_TICKS(50)) == pdTRUE) process(job);
        if (diagPending_) sendDiagnostics();
        savePoseIfIdle();
    }
}

void Commander::process(Job& job) {
    if (job.cmd.cmd == Cmd::Release) {
        ackRelease(job);
        return;
    }
    if (job.cmd.cmd == Cmd::Diag) {
        if (diagPending_) {
            ack(job, "diagnostica gia' in corso");
            return;
        }
        diagJob_ = job;
        diagPending_ = true;
        ctl_->requestDiagnostics();
        return;
    }
    if (job.cmd.cmd == Cmd::Track) skipOldTracks(job);
    char extra[256] = "";
    const char* error = execute(job, extra, sizeof(extra));
    ack(job, error, extra);
}

// Un flusso di track piu' veloce dei calcoli si metterebbe in coda e il braccio inseguirebbe il passato
void Commander::skipOldTracks(Job& job) {
    Job next;
    while (xQueuePeek(jobs_, &next, 0) == pdTRUE && next.cmd.cmd == Cmd::Track && next.from == job.from &&
           next.epoch == job.epoch && next.receivedAt - job.receivedAt < TRACK_GAP_MS) {
        ack(job, nullptr, ",\"skipped\":true");
        lastTrackAt_ = job.receivedAt;
        xQueueReceive(jobs_, &job, 0);
    }
}

void Commander::ackRelease(const Job& job) {
    Snapshot s = ctl_->snapshot();
    for (int i = 0; i < 50 && static_cast<int32_t>(s.releasesDone - job.releaseTicket) < 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        s = ctl_->snapshot();
    }
    if (static_cast<int32_t>(s.releasesDone - job.releaseTicket) < 0 || s.releasePending)
        ack(job, nullptr, ",\"pending\":true,\"warning\":\"impulsi ANCORA ATTIVI: il PCA9685 non risponde. Il release scatta "
                          "appena torna; per spegnere subito togli i 5 V ai servo\"");
    else
        ack(job, nullptr);
}

// Uno snapshot che comprende gia' tutti gli ordini inviati
Snapshot Commander::settledSnapshot() {
    Snapshot s = ctl_->snapshot();
    for (int i = 0; i < 40 && s.doneSeq != seq_; i++) {
        vTaskDelay(pdMS_TO_TICKS(3));
        s = ctl_->snapshot();
    }
    return s;
}

// Consegna l'ordine e aspetta che il controllo (al massimo un ciclo) lo accetti o lo scarti.
bool Commander::post(Order& o, OrderResult& result) {
    o.seq = seq_ + 1;
    if (!ctl_->post(o)) return false;
    seq_ = o.seq;
    const Snapshot s = settledSnapshot();
    result = s.doneResult;
    return s.doneSeq == seq_;
}

namespace {
const char* const BUSY = "controllo occupato, riprova";
const char* const CANCELLED = "annullato da hold, release o interruzione del bus";
const char* const IN_BENCH = "prova al banco in corso: prima release";
const char* const BUS_LOST = "PCA9685 non risponde: posizione mantenuta, comandi sospesi";
}  // namespace

const char* Commander::execute(const Job& job, char* extra, size_t extraSize) {
    // Un hold cambia l'epoch: i track dello stesso flusso restano fermi finche' non c'e' una pausa, altrimenti il
    // messaggio successivo annullerebbe subito il "Ferma".
    if (job.cmd.cmd == Cmd::Track) {
        const bool newStream = job.receivedAt - lastTrackAt_ >= TRACK_GAP_MS;
        lastTrackAt_ = job.receivedAt;
        if (newStream) trackEpoch_ = job.epoch;
        if (trackEpoch_ != job.epoch) return "track fermato da hold: interrompi il flusso per 1 s";
    }
    if (job.epoch != ctl_->epoch()) return CANCELLED;
    if (millis() - job.receivedAt > MAX_AGE_MS) return "comando rimasto in coda troppo a lungo";
    if (job.cmd.cmd == Cmd::Bench) return executeBench(job, extra, extraSize);
    return job.cmd.cmd == Cmd::Arm ? executeArm(job, extra, extraSize) : executeMotion(job, extra, extraSize);
}

const char* Commander::executeArm(const Job& job, char* extra, size_t extraSize) {
    const Snapshot s = settledSnapshot();
    if (s.busLost()) return BUS_LOST;
    if (s.state == State::Fault && !s.driver) return "PCA9685 non risponde: usa diag";
    if (s.state == State::Bench) return IN_BENCH;
    const bool simulated = s.sim || (s.state == State::Disarmed && !s.driver);
    if (!simulated && !s.poseKnown && !job.cmd.confirm) {
        const float* h = s.hardware;
        snprintf(extra, extraSize, ",\"confirm_required\":true,\"angles\":[%.1f,%.1f,%.1f,%.1f,%.1f]", h[0], h[1], h[2], h[3],
                 h[4]);
        return "posa del braccio sconosciuta: mettilo a mano in questi angoli e ripeti arm con confirm true";
    }
    Order o;
    o.type = Order::Type::Arm;
    o.epoch = job.epoch;
    o.confirmed = job.cmd.confirm;
    OrderResult result;
    if (!post(o, result)) return BUSY;
    if (result == OrderResult::Cancelled) return CANCELLED;
    if (result != OrderResult::Applied) return "arm rifiutato: lo stato e' appena cambiato, ricontrollalo";
    if (simulated) snprintf(extra, extraSize, ",\"sim\":true");
    return nullptr;
}

const char* Commander::executeBench(const Job& job, char* extra, size_t extraSize) {
    const Snapshot s = settledSnapshot();
    if (s.busLost()) return BUS_LOST;
    if (s.state == State::Bench) {
        if (job.cmd.id != s.benchJoint) return "e' in prova un altro giunto: prima release";
        const float us = job.cmd.v[0];
        if (us != 0 && us != pwm::benchStartUs(arm::JOINTS[job.cmd.id]) && std::fabs(us - s.benchUs) > pwm::BENCH_STEP_US)
            return "passo troppo lungo: al massimo 100 us per volta";
    } else {
        if (s.state != State::Disarmed) return "si comincia solo da disarmato: prima release";
        if (!s.driver) return "PCA9685 non risponde: usa diag";
        if (!job.cmd.confirm) {
            const arm::JointConfig& j = arm::JOINTS[job.cmd.id];
            snprintf(extra, extraSize, ",\"confirm_required\":true,\"angle\":%.1f,\"us\":%.0f", j.restDeg, pwm::benchStartUs(j));
            return "il servo scatta subito nella posa di riposo: mettilo a mano li' vicino e ripeti con confirm true";
        }
    }
    Order o;
    o.type = Order::Type::Bench;
    o.epoch = job.epoch;
    o.confirmed = job.cmd.confirm;
    o.joint = job.cmd.id;
    o.us = job.cmd.v[0];
    OrderResult result;
    if (!post(o, result)) return BUSY;
    if (result == OrderResult::Cancelled) return CANCELLED;
    if (result != OrderResult::Applied) return "rifiutato: lo stato e' appena cambiato";
    const Snapshot after = ctl_->snapshot();
    snprintf(extra, extraSize, ",\"us\":%.0f,\"channel\":%d", after.benchTargetUs, arm::JOINTS[o.joint].channel);
    return nullptr;
}

const char* Commander::solve(const protocol::Command& c, const float* now, float* target, char* extra, size_t extraSize) const {
    const arm::Vec3 point{c.v[0], c.v[1], c.v[2]};
    const bool look = c.cmd == Cmd::LookAt;
    // lookat: fra le soluzioni preferisce quella vicina alla posa attuale, cioe' il gesto piu' piccolo
    const arm::IkResult r = look ? arm::lookAt(point, site::mount().dirToBase({0, 0, 1}), now, now, solverWorkspace_, site::camera())
                                 : arm::inverse(point, now, solverWorkspace_);
    switch (r.status) {
        case arm::IkStatus::Ok: break;
        case arm::IkStatus::InvalidInput: return "punto non valido";
        case arm::IkStatus::Collision: return "raggiungibile solo passando in una zona vietata";
        default: return look ? "nessuna posa punta li'" : "punto irraggiungibile";
    }
    memcpy(target, r.deg, sizeof(r.deg));
    const int n = snprintf(extra, extraSize, ",\"angles\":[%.1f,%.1f,%.1f,%.1f,%.1f]", r.deg[0], r.deg[1], r.deg[2], r.deg[3], r.deg[4]);
    if (look) snprintf(extra + n, extraSize - n, ",\"aim_err_deg\":%.1f,\"roll_err_deg\":%.1f", r.aimErrDeg, r.rollErrDeg);
    else snprintf(extra + n, extraSize - n, ",\"pos_err_mm\":%.1f", r.posErrMm);
    return nullptr;
}

const char* Commander::executeMotion(const Job& job, char* extra, size_t extraSize) {
    const protocol::Command& c = job.cmd;
    const bool needsSolver = c.cmd == Cmd::Ik || c.cmd == Cmd::LookAt;
    float solved[NUM_JOINTS];
    // La verifica parte sempre da uno snapshot preso DOPO il calcolo. Se il braccio nel frattempo si sposta troppo il
    // controllo scarta l'ordine, e si verifica ancora una volta da dov'e' arrivato.
    for (int attempt = 0; attempt < 2; attempt++) {
        Snapshot s = settledSnapshot();
        for (int pass = 0; pass < 2; pass++) {
            if (s.busLost()) return BUS_LOST;
            if (!s.canMove()) {
                switch (s.state) {
                    case State::Arming: return "armamento in corso";
                    case State::Holding: return "armamento incompleto: ripeti arm";
                    case State::Fault: return "in fault: serve arm";
                    case State::Bench: return IN_BENCH;
                    default: return "non armato: serve arm";
                }
            }
            if (!needsSolver || attempt > 0 || pass > 0) break;
            float now[NUM_JOINTS];
            for (int i = 0; i < NUM_JOINTS; i++) now[i] = s.joints[i].position();
            if (const char* error = solve(c, now, solved, extra, extraSize)) return error;
            s = settledSnapshot();
        }

        Order o;
        o.type = c.cmd == Cmd::Track ? Order::Type::Track : Order::Type::Go;
        o.epoch = job.epoch;
        o.speed = c.speed;
        for (int i = 0; i < NUM_JOINTS; i++) {
            o.from[i] = s.joints[i].position();
            o.target[i] = s.joints[i].target();
        }
        switch (c.cmd) {
            case Cmd::Home:
                for (int i = 0; i < NUM_JOINTS; i++) o.target[i] = arm::JOINTS[i].restDeg;
                break;
            case Cmd::Move: o.target[c.id] = c.v[0]; break;
            case Cmd::Ik:
            case Cmd::LookAt: memcpy(o.target, solved, sizeof(o.target)); break;
            default: memcpy(o.target, c.v, sizeof(o.target)); break;  // pose, track
        }
        if (workspace_.poseBlocked(o.target)) return "posa in una zona vietata";
        if (o.type == Order::Type::Go && workspace_.pathBlocked(o.from, o.target)) return "percorso attraverso una zona vietata";
        if (trajectoryBlocked(s, o)) return "traiettoria attraverso una zona vietata";

        // Prima del moto, non durante: scrivere in flash ferma per un attimo anche il controllo
        if (!s.sim && !stored_.moving) store(s.hardware, true);

        OrderResult result;
        if (!post(o, result)) return BUSY;
        if (result == OrderResult::Applied) return nullptr;
        if (result == OrderResult::Cancelled) return CANCELLED;
        if (result == OrderResult::Refused) return "rifiutato: lo stato e' appena cambiato";
    }
    return "il braccio si muove troppo in fretta per verificare il percorso: riprova quando rallenta";
}

// pathBlocked() suppone un percorso rettilineo nei giunti. Non lo e' quando il braccio e' gia' in moto ne' durante un
// track: qui si simula il moto con lo stesso codice del controllo e si guarda dove passa davvero.
// Lontano dagli ostacoli basta una verifica ogni tanto: con clearance c, nessuna posa a meno di c mm puo' toccarli.
// Vicino si campiona ogni STEP_MM, chiedendo mezzo passo di margine per cio' che sta fra due campioni.
bool Commander::trajectoryBlocked(const Snapshot& s, const Order& o) const {
    constexpr int MAX_STEPS = 20000;     // 400 s: oltre il moto piu' lungo a velocita' minima
    constexpr float MARGIN = STEP_MM / 2;
    constexpr float NOISE = 0.1f;        // mm: arrotondamenti
    arm::JointMotion joints[NUM_JOINTS];
    float previous[NUM_JOINTS], deg[NUM_JOINTS], checked[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints[i] = s.joints[i];
        previous[i] = checked[i] = joints[i].position();
    }
    float clearance = workspace_.clearance(checked);
    // Chi parte troppo vicino (o dentro) puo' solo allontanarsi, finche' non ha ritrovato il margine
    bool escaping = clearance < MARGIN;
    float best = clearance;
    applyMotion(joints, o);
    for (int step = 0; step < MAX_STEPS; step++) {
        bool settled = true;
        for (int i = 0; i < NUM_JOINTS; i++) {
            deg[i] = joints[i].step(arm::CONTROL_DT);
            settled = settled && joints[i].settled();
        }
        if (escaping || static_cast<float>(arm::pathSamples(checked, deg, 1.0f)) >= clearance) {
            const int samples = arm::pathSamples(previous, deg, STEP_MM);
            for (int k = 1; k <= samples; k++) {
                for (int i = 0; i < NUM_JOINTS; i++)
                    checked[i] = previous[i] + (deg[i] - previous[i]) * static_cast<float>(k) / static_cast<float>(samples);
                clearance = workspace_.clearance(checked);
                if (clearance >= MARGIN) escaping = false;
                else if (!escaping || clearance < best - NOISE) return true;
                best = std::fmax(best, clearance);
            }
        }
        if (settled) return false;  // l'arrivo e' gia' stato controllato con poseBlocked()
        memcpy(previous, deg, sizeof(previous));
    }
    return true;
}

void Commander::sendDiagnostics() {
    Diagnostics d;
    if (!ctl_->takeDiagnostics(d)) return;
    diagPending_ = false;

    JsonDocument doc;
    char hex[8];
    doc["type"] = "diag";
    if (diagJob_.cmd.hasReq) doc["req"] = diagJob_.cmd.req;

    JsonObject i2c = doc["i2c"].to<JsonObject>();
    i2c["sda_pin"] = Controller::PIN_SDA;
    i2c["scl_pin"] = Controller::PIN_SCL;
    i2c["sda_high"] = d.sdaHigh;
    i2c["scl_high"] = d.sclHigh;
    // Dato grezzo: livello letto col pull-down interno. HIGH = c'e' un pull-up esterno alimentato
    auto addTest = [&](const char* key, const Pca9685::LineTest& t) {
        if (!t.done) {
            i2c[key] = nullptr;
            return;
        }
        i2c[key]["sda"] = t.sda;
        i2c[key]["scl"] = t.scl;
    };
    addTest("pulldown_boot", d.bootTest);
    addTest("pulldown_now", d.liveTest);  // null: non eseguito, PCA presente o servo accesi
    i2c["scanned"] = d.scanned;
    JsonArray found = i2c["found"].to<JsonArray>();
    for (int i = 0; i < d.foundCount; i++) {
        snprintf(hex, sizeof(hex), "0x%02X", d.found[i]);
        found.add(hex);
    }

    JsonObject pca = doc["pca"].to<JsonObject>();
    if (d.mode1Ok) {
        snprintf(hex, sizeof(hex), "0x%02X", d.mode1);
        pca["mode1"] = hex;
    } else {
        pca["mode1"] = nullptr;
    }
    if (d.prescaleOk) pca["prescale"] = d.prescale;
    else pca["prescale"] = nullptr;
    pca["prescale_expected"] = pwm::PRESCALE;

    doc["diagnosis"] = diagnosis(d, 0x40);

    JsonObject control = doc["control"].to<JsonObject>();  // valori dall'ultima diag
    control["jitter_max_us"] = d.jitterMaxUs;
    control["exec_max_us"] = d.execMaxUs;
    control["late_cycles"] = d.lateCycles;
    control["cycles"] = d.cycles;

    JsonObject sys = doc["system"].to<JsonObject>();
    sys["reset_reason"] = resetReason();
    sys["heap_free"] = ESP.getFreeHeap();
    sys["heap_min"] = ESP.getMinFreeHeap();
    sys["chip_temp"] = round1(temperatureRead());
    sys["wifi"] = WiFi.isConnected();
    if (WiFi.isConnected()) {
        sys["ip"] = WiFi.localIP().toString();
        sys["rssi"] = WiFi.RSSI();
    }

    String out;
    serializeJson(doc, out);
    send_(diagJob_.from, out.c_str(), out.length());
}
