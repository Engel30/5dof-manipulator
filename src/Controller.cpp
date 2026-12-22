#include "Controller.h"

#include <esp_task_wdt.h>
#include <esp_timer.h>

#include <cmath>

#include "Pwm.h"

using arm::NUM_JOINTS;

namespace {
constexpr uint32_t PERIOD_MS = static_cast<uint32_t>(arm::CONTROL_DT * 1000.0f + 0.5f);
constexpr uint32_t JOINT_ON_MS = 400;        // un servo alla volta: niente spunto di corrente sommato
constexpr uint32_t TRACK_TIMEOUT_MS = 500;
constexpr uint32_t HEALTH_MS = 1000;
constexpr uint32_t RETRY_MS = 200;           // fra due tentativi falliti
constexpr uint32_t BENCH_TIMEOUT_MS = 60000;  // prova abbandonata: meglio spegnere che lasciare un servo sotto sforzo
constexpr uint8_t BENCH_ONSET = 1;           // se l'ESP si riavvia a meta' prova, l'impulso non passa per una posa: si spegne
constexpr int MAX_FAILURES = 3;
constexpr int RESTART_BUS_EVERY = 10;        // tentativi falliti fra un riavvio e l'altro della periferica I2C
constexpr float MAX_DRIFT_DEG = 3.0f;        // scarto ammesso fra il punto di partenza verificato e quello reale
constexpr uint8_t SCAN_FIRST = 0x03, SCAN_LAST = 0x77;
constexpr int SCAN_PER_TICK = 8;             // ~2 ms per ciclo: la scansione non disturba il moto

// Confronto fra millis() valido anche dopo il giro del contatore (49 giorni)
bool due(uint32_t now, uint32_t at) { return static_cast<int32_t>(now - at) >= 0; }

constexpr const char* WARN_BUS = "PCA9685 non risponde: posizione mantenuta, moto sospeso";
constexpr const char* FAULT_RESET = "PCA9685 riavviato: controlla i 3,3 V";
}  // namespace

const char* toString(State s) {
    switch (s) {
        case State::Disarmed: return "disarmed";
        case State::Arming: return "arming";
        case State::Ready: return "ready";
        case State::Holding: return "holding";
        case State::Fault: return "fault";
        case State::Bench: return "bench";
    }
    return "?";
}

void applyMotion(arm::JointMotion* joints, const Order& o) {
    if (o.type == Order::Type::Track) {
        // Target che si muove: ogni giunto insegue coi propri limiti, senza sincronia
        for (int i = 0; i < NUM_JOINTS; i++) {
            joints[i].setScale(1.0f, 1.0f);
            joints[i].setTarget(o.target[i]);
        }
    } else {
        arm::synchronize(joints, NUM_JOINTS, o.target, o.speed);
    }
}

// ---------------------------------------------------------------- interfaccia per gli altri task

void Controller::begin(const float* pose, const char* warning) {
    warning_ = warning;
    for (int i = 0; i < NUM_JOINTS; i++) {
        const arm::JointConfig& c = arm::JOINTS[i];
        joints_[i].configure(c.minDeg, c.maxDeg, c.maxVel, c.maxAcc);
        joints_[i].reset(pose[i]);
        hardware_[i] = joints_[i].position();
    }
    pinMode(PIN_HOLD_BUTTON, INPUT_PULLUP);
    pca_.startBus();
    for (int attempt = 0; attempt < MAX_FAILURES && !driverOk_; attempt++) acquireDriver();
    if (!driverOk_) {
        // Solo se il chip tace: se risponde i pull-up ci sono, e potrebbe star tenendo su il braccio
        pca_.stopBus();
        diag_.bootTest = pca_.testPullups();
        pca_.startBus();
    }
    probeAt_ = millis() + HEALTH_MS;
    orders_ = xQueueCreate(16, sizeof(Order));
    publish();
    // Core 1, sopra loop() e al worker; WiFi e AsyncTCP stanno sul core 0
    xTaskCreatePinnedToCore(taskEntry, "controllo", 6144, this, 15, nullptr, 1);
}

// L'epoch cambia PRIMA del flag: un ordine vecchio o viene scartato, o viene fermato al ciclo dopo.
void Controller::requestHold() {
    epoch_++;
    holdRequested_ = true;
}

uint32_t Controller::requestRelease() {
    epoch_++;
    return ++releasesRequested_;
}

bool Controller::post(const Order& o) { return xQueueSend(orders_, &o, 0) == pdTRUE; }

Snapshot Controller::snapshot() {
    portENTER_CRITICAL(&mux_);
    Snapshot s = shared_;
    portEXIT_CRITICAL(&mux_);
    return s;
}

bool Controller::takeDiagnostics(Diagnostics& out) {
    if (!diagReady_) return false;
    out = diag_;  // il task di controllo non la tocca piu' finche' non arriva una nuova richiesta
    diagReady_ = false;
    return true;
}

// ---------------------------------------------------------------- task di controllo

void Controller::taskEntry(void* self) { static_cast<Controller*>(self)->run(); }

void Controller::run() {
    esp_task_wdt_add(nullptr);
    TickType_t wake = xTaskGetTickCount();
    int64_t previous = 0;
    for (;;) {
        const int64_t start = esp_timer_get_time();
        if (previous) {
            const int64_t error = start - previous - static_cast<int64_t>(PERIOD_MS) * 1000;
            jitterMaxUs_ = max(jitterMaxUs_, static_cast<uint32_t>(error < 0 ? -error : error));
        }
        previous = start;
        cycles_++;

        tick(millis());

        execMaxUs_ = max(execMaxUs_, static_cast<uint32_t>(esp_timer_get_time() - start));
        esp_task_wdt_reset();
        // Dopo uno stallo non si recuperano i cicli persi: eseguirli di fila farebbe scattare il braccio.
        if (xTaskGetTickCount() - wake >= 2 * pdMS_TO_TICKS(PERIOD_MS)) {
            wake = xTaskGetTickCount();
            lateCycles_++;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}

void Controller::tick(uint32_t now) {
    // Pulsante BOOT: finche' e' premuto nessun ordine passa
    if (digitalRead(PIN_HOLD_BUTTON) == LOW) requestHold();

    const uint32_t releases = releasesRequested_.load();
    const bool doHold = holdRequested_.exchange(false);
    if (releases != releasesDone_) {
        release(now);
        releasesDone_ = releases;
    } else if (doHold) {
        hold();
    }

    Order o;
    while (xQueueReceive(orders_, &o, 0) == pdTRUE) {
        doneResult_ = o.epoch == epoch_.load() ? apply(o, now) : OrderResult::Cancelled;
        doneSeq_ = o.seq;
    }

    if (tracking_ && now - lastTrackAt_ > TRACK_TIMEOUT_MS) hold();

    if (state_ == State::Arming && due(now, nextJointAt_)) {
        int next = 0;
        while (next < NUM_JOINTS && on_[next]) next++;
        if (next < NUM_JOINTS) {
            on_[next] = true;
            nextJointAt_ = now + JOINT_ON_MS;
        } else {
            state_ = State::Ready;
        }
    }

    if ((state_ == State::Ready || state_ == State::Holding) && !busLost_)
        for (auto& j : joints_) j.step(arm::CONTROL_DT);

    if (busLost_ || releasePending_) recover(now);
    else if (state_ == State::Bench) updateBench(now);
    else if (powered() > 0 && !sim_) updateHardware(now);
    else if (powered() == 0 && scanAddress_ == 0 && due(now, probeAt_)) probeDriver(now);

    diagnosticsStep();
    publish();
}

int Controller::powered() const {
    int n = 0;
    for (bool on : on_) n += on;
    return n;
}

OrderResult Controller::apply(const Order& o, uint32_t now) {
    if (busLost_ || releasePending_) return OrderResult::Refused;
    if (o.type == Order::Type::Bench) return bench(o, now);
    if (state_ == State::Bench) return OrderResult::Refused;
    if (o.type == Order::Type::Arm) return startArming(o, now);
    if (powered() < NUM_JOINTS || (state_ != State::Ready && state_ != State::Holding)) return OrderResult::Refused;
    // Il percorso e' stato verificato da o.from: se nel frattempo il braccio e' altrove, la verifica non vale
    for (int i = 0; i < NUM_JOINTS; i++)
        if (std::fabs(joints_[i].position() - o.from[i]) > MAX_DRIFT_DEG) return OrderResult::Drifted;
    applyMotion(joints_, o);
    tracking_ = o.type == Order::Type::Track;
    lastTrackAt_ = now;
    warning_ = "";
    state_ = State::Ready;
    return OrderResult::Applied;
}

OrderResult Controller::startArming(const Order& o, uint32_t now) {
    if (state_ == State::Arming || state_ == State::Ready) return OrderResult::Applied;
    if (state_ == State::Holding) {
        // Armamento sospeso da un hold, o ripreso a meta' dopo un riavvio: si continua coi giunti ancora spenti
        if (powered() == NUM_JOINTS) return OrderResult::Applied;
        if (!sim_ && !poseKnown_ && !o.confirmed) return OrderResult::Refused;
        poseKnown_ = poseKnown_ || !sim_;
        warning_ = "";
        state_ = State::Arming;
        nextJointAt_ = now;
        return OrderResult::Applied;
    }
    // La simulazione parte solo da disarmed: dopo un fault il braccio vero c'e', non va finto.
    const bool simulate = state_ == State::Disarmed && !driverOk_;
    if (!simulate) {
        // Ricontrollato qui: il PCA9685 puo' essere comparso dopo che il comando e' stato accettato come simulazione
        if (!poseKnown_ && !o.confirmed) return OrderResult::Refused;
        driverOk_ = pca_.init();
        if (!driverOk_) return OrderResult::Refused;
        maybePulsing_ = false;
        mayAdopt_ = false;
        poseKnown_ = true;
    }
    sim_ = simulate;
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints_[i].reset(hardware_[i]);
        lastCount_[i] = 0;  // 0 non e' un impulso valido: forza la prima scrittura
        on_[i] = false;
    }
    fault_ = warning_ = "";
    healthAt_ = now + HEALTH_MS;
    nextJointAt_ = now;
    state_ = State::Arming;
    return OrderResult::Applied;
}

// Un servo solo, a impulsi in us. Il primo ordine lo accende nella sua posa di riposo, qualunque us abbia chiesto: da li' ci
// si sposta a piccoli passi. Non passa dagli angoli, quindi alla fine la posa e' sconosciuta.
OrderResult Controller::bench(const Order& o, uint32_t now) {
    if (state_ == State::Bench) {
        const float start = pwm::benchStartUs(arm::JOINTS[benchJoint_]);
        const float target = o.us == 0 ? start : o.us;
        if (o.joint != benchJoint_ || (target != start && std::fabs(target - benchUs_) > pwm::BENCH_STEP_US + 0.5f)) return OrderResult::Refused;
        benchTargetUs_ = target;
        benchSeenAt_ = now;
        return OrderResult::Applied;
    }
    if (state_ != State::Disarmed || !driverOk_ || !o.confirmed) return OrderResult::Refused;
    driverOk_ = pca_.init();  // parte da tutte le uscite spente
    if (!driverOk_) return OrderResult::Refused;
    mayAdopt_ = poseKnown_ = false;
    benchJoint_ = o.joint;
    benchUs_ = benchTargetUs_ = pwm::benchStartUs(arm::JOINTS[o.joint]);
    lastCount_[benchJoint_] = 0;
    on_[benchJoint_] = true;
    benchSeenAt_ = now;
    healthAt_ = now + HEALTH_MS;
    fault_ = warning_ = "";
    state_ = State::Bench;
    return OrderResult::Applied;
}

// Al contrario del braccio armato, qui nel dubbio si spegne: c'e' un servo solo e il braccio e' sostenuto a mano.
void Controller::updateBench(uint32_t now) {
    if (now - benchSeenAt_ > BENCH_TIMEOUT_MS) {
        release(now);
        if (state_ == State::Disarmed) warning_ = "prova al banco spenta: nessun comando da 60 s";
        return;
    }
    if (due(now, healthAt_)) {
        Pca9685::Health h = pca_.check();
        if (h == Pca9685::Health::NoAnswer) h = pca_.check();
        if (h == Pca9685::Health::Lost) {
            enterFault(FAULT_RESET);
            return;
        }
        if (h == Pca9685::Health::NoAnswer) {
            release(now);
            return;
        }
        healthAt_ = now + HEALTH_MS;
    }
    const float step = pwm::BENCH_US_PER_S * arm::CONTROL_DT;
    benchUs_ += pwm::clampf(benchTargetUs_ - benchUs_, -step, step);
    const uint16_t count = pwm::usToCount(benchUs_);
    if (count == lastCount_[benchJoint_]) return;
    const uint8_t channel = static_cast<uint8_t>(arm::JOINTS[benchJoint_].channel);
    maybePulsing_ = true;
    if (!pca_.setCount(channel, count, BENCH_ONSET) && !pca_.setCount(channel, count, BENCH_ONSET)) {
        release(now);
        return;
    }
    lastCount_[benchJoint_] = count;
}

void Controller::hold() {
    tracking_ = false;
    benchTargetUs_ = benchUs_;
    if (releasePending_ && benchJoint_ < 0) {  // chi preme Ferma dopo un release non ancora eseguito vuole che il braccio resti su
        releasePending_ = false;
        warning_ = busLost_ ? WARN_BUS : "";
    }
    if (state_ != State::Ready && state_ != State::Holding && state_ != State::Arming) return;
    arm::holdTogether(joints_, NUM_JOINTS);
    state_ = State::Holding;
}

void Controller::release(uint32_t now) {
    if (sim_) {
        sim_ = false;
        const bool known = poseKnown_;
        finishRelease();
        poseKnown_ = known;  // il braccio vero non e' stato toccato
        return;
    }
    mayAdopt_ = false;
    tracking_ = false;
    bool off = false;
    for (int attempt = 0; attempt < MAX_FAILURES && !off; attempt++) off = pca_.allOff();
    if (!off) driverOk_ = false;
    if (off || !maybePulsing_) {
        finishRelease();
        return;
    }
    // Gli impulsi ci sono ancora: il braccio resta dov'e' e il release si completa appena il bus torna
    if (state_ != State::Fault) {
        for (int i = 0; i < NUM_JOINTS; i++) joints_[i].reset(hardware_[i]);
        state_ = State::Holding;
    }
    releasePending_ = true;
    retryAt_ = now + RETRY_MS;
    warning_ = "release in attesa: PCA9685 non risponde e gli impulsi sono ancora attivi. Togli i 5 V ai servo";
}

void Controller::finishRelease() {
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints_[i].reset(hardware_[i]);
        on_[i] = false;
    }
    benchJoint_ = -1;
    maybePulsing_ = busLost_ = releasePending_ = tracking_ = poseKnown_ = false;
    fault_ = warning_ = "";
    state_ = State::Disarmed;
}

// Solo quando il chip ha perso la configurazione: gli impulsi sono gia' spariti e il braccio non e' piu' sostenuto.
void Controller::enterFault(const char* reason) {
    if (pca_.allOff()) maybePulsing_ = false;
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints_[i].reset(hardware_[i]);
        on_[i] = false;
    }
    benchJoint_ = -1;
    driverOk_ = tracking_ = busLost_ = releasePending_ = poseKnown_ = false;
    fault_ = reason;
    warning_ = "";
    state_ = State::Fault;
}

// Il chip non risponde, ma di norma continua da solo a generare gli ultimi impulsi: il braccio e' sostenuto.
// Ci si ferma li', a velocita' zero, e si aspetta. Il moto interrotto non riprende da solo.
void Controller::suspend(uint32_t now) {
    epoch_++;  // scarta anche gli ordini in coda e il flusso di track in corso
    for (int i = 0; i < NUM_JOINTS; i++) joints_[i].reset(hardware_[i]);
    driverOk_ = tracking_ = false;
    busLost_ = true;
    failures_ = 1;
    retryAt_ = now + RETRY_MS;
    warning_ = WARN_BUS;
    state_ = State::Holding;
}

void Controller::recover(uint32_t now) {
    if (!due(now, retryAt_)) return;
    retryAt_ = now + RETRY_MS;
    Pca9685::Health h = Pca9685::Health::NoAnswer;
    if (releasePending_) {
        if (pca_.allOff()) {
            finishRelease();
            return;
        }
    } else {
        h = pca_.check();
    }
    if (h == Pca9685::Health::Lost) {
        enterFault(FAULT_RESET);
        return;
    }
    if (h == Pca9685::Health::Ok) {
        bool ok = true;
        for (int i = 0; i < NUM_JOINTS && ok; i++) {
            const uint8_t channel = static_cast<uint8_t>(arm::JOINTS[i].channel);
            if (!on_[i]) continue;
            if (lastCount_[i] != 0) {
                ok = pca_.setCount(channel, lastCount_[i]);  // stesso conteggio di prima dell'interruzione
                continue;
            }
            // Si era perso il bus proprio mentre questo giunto veniva acceso: si guarda se l'ordine era arrivato
            uint16_t count = 0;
            const Pca9685::Channel c = pca_.readChannel(channel, count);
            if (c == Pca9685::Channel::Unreadable) ok = false;
            else if (c == Pca9685::Channel::Pulsing) lastCount_[i] = count;
            else on_[i] = false;
        }
        if (ok) {
            if (powered() == 0) finishRelease();  // nemmeno il primo giunto si era acceso
            busLost_ = false;
            driverOk_ = true;
            failures_ = 0;
            healthAt_ = now + HEALTH_MS;
            warning_ = "il PCA9685 aveva smesso di rispondere: moto interrotto, controlla il cavo I2C";
            return;
        }
    }
    if (++failures_ % RESTART_BUS_EVERY == 0) restartBus();
}

void Controller::restartBus() {
    pca_.stopBus();
    pca_.startBus();
}

void Controller::updateHardware(uint32_t now) {
    if (due(now, healthAt_)) {
        Pca9685::Health h = pca_.check();
        if (h == Pca9685::Health::NoAnswer) h = pca_.check();  // un disturbo isolato non deve interrompere un moto
        if (h == Pca9685::Health::Lost) {
            enterFault(FAULT_RESET);
            return;
        }
        if (h == Pca9685::Health::NoAnswer) {
            suspend(now);
            return;
        }
        healthAt_ = now + HEALTH_MS;
    }
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (!on_[i]) continue;
        const uint16_t count = pwm::usToCount(pwm::angleToUs(arm::JOINTS[i], joints_[i].position()));
        if (count != lastCount_[i]) {
            const uint8_t channel = static_cast<uint8_t>(arm::JOINTS[i].channel);
            maybePulsing_ = true;
            if (!pca_.setCount(channel, count) && !pca_.setCount(channel, count)) {
                suspend(now);
                return;
            }
            lastCount_[i] = count;
        }
        hardware_[i] = joints_[i].position();
    }
}

// Primo contatto col chip. Se sta gia' generando gli impulsi di questo firmware (ESP riavviato, PCA no) il braccio e'
// sostenuto: si riprende da quella posa senza scrivere nulla. Altrimenti lo si configura, a uscite spente.
void Controller::acquireDriver() {
    if (mayAdopt_ && state_ == State::Disarmed) {
        const Pca9685::Health h = pca_.check();
        if (h == Pca9685::Health::NoAnswer) return;
        if (h == Pca9685::Health::Ok) {
            if (adoptPose()) return;
            if (mayAdopt_) return;  // lettura incerta: si riprova, senza spegnere
        }
    }
    driverOk_ = pca_.init();
    if (driverOk_) maybePulsing_ = mayAdopt_ = false;
}

// true: posa ripresa. false con mayAdopt_ ancora vero: lettura non riuscita. false con mayAdopt_ falso: niente da riprendere.
bool Controller::adoptPose() {
    uint16_t counts[NUM_JOINTS] = {0};
    float angles[NUM_JOINTS] = {0};
    int active = 0;
    for (int i = 0; i < NUM_JOINTS; i++) {
        const arm::JointConfig& c = arm::JOINTS[i];
        switch (pca_.readChannel(static_cast<uint8_t>(c.channel), counts[i])) {
            case Pca9685::Channel::Unreadable: return false;
            case Pca9685::Channel::Off: counts[i] = 0; continue;
            case Pca9685::Channel::Foreign: mayAdopt_ = false; return false;
            case Pca9685::Channel::Pulsing: break;
        }
        angles[i] = pwm::clampf(pwm::countToAngle(c, counts[i]), c.minDeg, c.maxDeg);
        // Un impulso che questo firmware non genererebbe (es. limiti cambiati) non e' una posa da cui ripartire
        if (pwm::usToCount(pwm::angleToUs(c, angles[i])) != counts[i]) {
            mayAdopt_ = false;
            return false;
        }
        active++;
    }
    mayAdopt_ = false;
    if (active == 0) return false;
    for (int i = 0; i < NUM_JOINTS; i++) {
        lastCount_[i] = counts[i];
        on_[i] = counts[i] != 0;
        if (on_[i]) {
            joints_[i].reset(angles[i]);
            hardware_[i] = angles[i];
        }
    }
    driverOk_ = maybePulsing_ = true;
    poseKnown_ = active == NUM_JOINTS;
    healthAt_ = millis() + HEALTH_MS;
    warning_ = poseKnown_ ? "ESP32 riavviato: posa ripresa dal PCA9685"
                          : "ESP32 riavviato durante l'accensione: alcuni giunti sono spenti, serve arm";
    state_ = State::Holding;
    return true;
}

// Solo a servo spenti: cerca il PCA9685 e, quando lo trova, lo configura. Non arma mai.
void Controller::probeDriver(uint32_t now) {
    probeAt_ = now + HEALTH_MS;
    if (driverOk_) {
        const Pca9685::Health h = pca_.check();
        if (h == Pca9685::Health::Ok) {
            failures_ = 0;
            return;
        }
        if (h == Pca9685::Health::NoAnswer && ++failures_ < MAX_FAILURES) return;
        driverOk_ = false;
    }
    acquireDriver();
    if (driverOk_) failures_ = 0;
    else if (++failures_ % RESTART_BUS_EVERY == 0) restartBus();
}

// Diagnostica a fette, nel task che possiede il bus: nessun lock e nessun ciclo lungo.
void Controller::diagnosticsStep() {
    if (scanAddress_ == 0) {
        if (diagReady_ || !diagRequested_.exchange(false)) return;
        const Pca9685::LineTest boot = diag_.bootTest;
        diag_ = Diagnostics();
        diag_.bootTest = boot;
        diag_.sdaHigh = pca_.sdaHigh();
        diag_.sclHigh = pca_.sclHigh();
        // Mai con i servo accesi, nemmeno quando il chip non risponde ma potrebbe ancora generare impulsi
        if (powered() == 0 && !maybePulsing_ && !driverOk_) {
            pca_.stopBus();
            diag_.liveTest = pca_.testPullups();
            pca_.startBus();
        }
        scanAddress_ = SCAN_FIRST;
        return;
    }
    // Con una linea bloccata bassa ogni indirizzo andrebbe in timeout: scansione inutile
    if (diag_.sdaHigh && diag_.sclHigh) {
        const int64_t start = esp_timer_get_time();
        for (int i = 0; i < SCAN_PER_TICK && scanAddress_ <= SCAN_LAST; i++, scanAddress_++) {
            if (pca_.probe(scanAddress_) && diag_.foundCount < Diagnostics::MAX_FOUND)
                diag_.found[diag_.foundCount++] = scanAddress_;
            if (esp_timer_get_time() - start > 6000) {  // bus lento: si prosegue al prossimo ciclo
                scanAddress_++;
                break;
            }
        }
        if (scanAddress_ <= SCAN_LAST) return;
        diag_.scanned = true;
    }
    scanAddress_ = 0;
    diag_.mode1Ok = pca_.readRegister(0x00, diag_.mode1);
    diag_.prescaleOk = pca_.readRegister(0xFE, diag_.prescale);
    diag_.jitterMaxUs = jitterMaxUs_;
    diag_.execMaxUs = execMaxUs_;
    diag_.lateCycles = lateCycles_;
    diag_.cycles = cycles_;
    jitterMaxUs_ = execMaxUs_ = lateCycles_ = cycles_ = 0;
    diagReady_ = true;
}

void Controller::publish() {
    bool moving = false;
    for (const auto& j : joints_) moving = moving || !j.settled();
    if (state_ == State::Bench) moving = benchUs_ != benchTargetUs_;
    const int on = powered();
    portENTER_CRITICAL(&mux_);
    shared_.state = state_;
    shared_.fault = fault_;
    shared_.warning = warning_;
    shared_.driver = driverOk_;
    shared_.poseKnown = poseKnown_;
    shared_.releasePending = releasePending_;
    shared_.sim = sim_;
    shared_.moving = moving && on > 0;
    shared_.powered = on;
    shared_.benchJoint = benchJoint_;
    shared_.benchUs = benchUs_;
    shared_.benchTargetUs = benchTargetUs_;
    shared_.doneSeq = doneSeq_;
    shared_.doneResult = doneResult_;
    shared_.releasesDone = releasesDone_;
    for (int i = 0; i < NUM_JOINTS; i++) {
        shared_.joints[i] = joints_[i];
        shared_.hardware[i] = hardware_[i];
    }
    portEXIT_CRITICAL(&mux_);
}
