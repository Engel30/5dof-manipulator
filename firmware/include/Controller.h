#pragma once
// Macchina a stati e task di controllo a 50 Hz. E' l'unico codice che tocca il bus I2C e che muove il braccio.
// Dagli altri task si usano solo i metodi pubblici: ordini in coda, hold/release immediati, snapshot in lettura.
#include <Arduino.h>

#include <atomic>

#include "ArmConfig.h"
#include "JointMotion.h"
#include "Pca9685.h"

enum class State : uint8_t { Disarmed, Arming, Ready, Holding, Fault, Bench };
const char* toString(State s);

enum class OrderResult : uint8_t { Applied, Cancelled, Drifted, Refused };

struct Snapshot {
    State state = State::Disarmed;
    const char* fault = "";
    const char* warning = "";   // qualcosa da sapere, con il braccio ancora sostenuto
    bool driver = false;        // PCA9685 presente e configurato
    bool poseKnown = false;     // gli angoli comandati corrispondono a dove sta davvero il braccio
    bool releasePending = false;  // release chiesto, ma il chip non risponde: impulsi ancora attivi
    bool sim = false;      // armato senza PCA9685
    bool moving = false;
    int powered = 0;       // giunti gia' accesi (o simulati)
    uint32_t doneSeq = 0;  // ultimo ordine consumato, con il suo esito
    OrderResult doneResult = OrderResult::Applied;
    uint32_t releasesDone = 0;
    arm::JointMotion joints[arm::NUM_JOINTS];  // stato completo: permette di simulare la traiettoria in anticipo
    float hardware[arm::NUM_JOINTS] = {0};     // ultima posa comandata ai servo veri (esclusa la simulazione)
    int benchJoint = -1;   // giunto in prova da solo, -1 = nessuno
    float benchUs = 0, benchTargetUs = 0;
    // Armato davvero ma il bus non risponde: la posizione e' tenuta dal chip, comandare non si puo'
    bool busLost() const { return powered > 0 && !sim && !driver; }
    bool canMove() const {
        return (state == State::Ready || state == State::Holding) && powered == arm::NUM_JOINTS && !busLost();
    }
};

struct Order {
    enum class Type : uint8_t { Arm, Go, Track, Bench } type = Type::Go;
    uint32_t epoch = 0;
    uint32_t seq = 0;
    float target[arm::NUM_JOINTS] = {0};
    float from[arm::NUM_JOINTS] = {0};  // posizione da cui il percorso e' stato verificato
    float speed = 1.0f;
    bool confirmed = false;             // Arm: il braccio e' stato messo a mano nella posa indicata
    int joint = 0;                      // Bench
    float us = 0;
};

// Applica un ordine di moto ai giunti. Condivisa fra controllo e verifica preventiva: devono fare la stessa cosa.
void applyMotion(arm::JointMotion* joints, const Order& o);

struct Diagnostics {
    static constexpr int MAX_FOUND = 16;
    bool sdaHigh = false, sclHigh = false;       // a riposo, col pull-up interno
    Pca9685::LineTest bootTest, liveTest;        // pull-up esterni
    bool scanned = false;
    int foundCount = 0;
    uint8_t found[MAX_FOUND] = {0};
    bool mode1Ok = false, prescaleOk = false;
    uint8_t mode1 = 0, prescale = 0;
    uint32_t jitterMaxUs = 0, execMaxUs = 0, lateCycles = 0, cycles = 0;  // dall'ultima diag
};

class Controller {
public:
    static constexpr int PIN_SDA = 8, PIN_SCL = 9, PIN_HOLD_BUTTON = 0;

    // pose: dove portare i servo al prossimo arm, se non c'e' una posa da riprendere dal chip
    void begin(const float* pose, const char* warning = "");

    // Non bloccano mai e scavalcano la coda. Ogni ordine nato prima viene scartato (vedi epoch).
    void requestHold();
    uint32_t requestRelease();  // ritorna il numero da confrontare con Snapshot::releasesDone
    uint32_t epoch() const { return epoch_.load(); }

    bool post(const Order& o);  // false se la coda e' piena
    Snapshot snapshot();

    void requestDiagnostics() { diagRequested_ = true; }
    bool takeDiagnostics(Diagnostics& out);

private:
    friend struct FirmwareTest;

    static void taskEntry(void* self);
    void run();
    void tick(uint32_t now);
    OrderResult apply(const Order& o, uint32_t now);
    OrderResult startArming(const Order& o, uint32_t now);
    OrderResult bench(const Order& o, uint32_t now);
    void updateBench(uint32_t now);
    void hold();
    void release(uint32_t now);
    void finishRelease();
    void enterFault(const char* reason);
    void suspend(uint32_t now);
    void recover(uint32_t now);
    void updateHardware(uint32_t now);
    void acquireDriver();
    bool adoptPose();
    void probeDriver(uint32_t now);
    void restartBus();
    int powered() const;
    void diagnosticsStep();
    void publish();

    Pca9685 pca_{PIN_SDA, PIN_SCL, 0x40};
    arm::JointMotion joints_[arm::NUM_JOINTS];
    float hardware_[arm::NUM_JOINTS] = {0};
    uint16_t lastCount_[arm::NUM_JOINTS] = {0};

    State state_ = State::Disarmed;
    const char* fault_ = "";
    const char* warning_ = "";
    bool on_[arm::NUM_JOINTS] = {false};  // giunti accesi (o simulati)
    bool driverOk_ = false, sim_ = false, tracking_ = false, poseKnown_ = false;
    bool busLost_ = false, releasePending_ = false;
    bool mayAdopt_ = true;  // finche' non si sa che gli impulsi li ha gia' spenti o accesi questo avvio
    bool maybePulsing_ = false;  // impulsi inviati e spegnimento non ancora confermato dal chip
    int benchJoint_ = -1;  // resta impostato finche' gli impulsi di prova non sono spenti
    float benchUs_ = 0, benchTargetUs_ = 0;
    uint32_t benchSeenAt_ = 0;
    int failures_ = 0;
    uint32_t nextJointAt_ = 0, lastTrackAt_ = 0, healthAt_ = 0, retryAt_ = 0, probeAt_ = 0, doneSeq_ = 0;
    OrderResult doneResult_ = OrderResult::Applied;
    uint32_t releasesDone_ = 0;

    QueueHandle_t orders_ = nullptr;
    std::atomic<uint32_t> epoch_{0};
    std::atomic<bool> holdRequested_{false};
    std::atomic<uint32_t> releasesRequested_{0};
    std::atomic<bool> diagRequested_{false}, diagReady_{false};

    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
    Snapshot shared_;
    Diagnostics diag_;
    uint8_t scanAddress_ = 0;  // 0 = nessuna diagnostica in corso
    uint32_t jitterMaxUs_ = 0, execMaxUs_ = 0, lateCycles_ = 0, cycles_ = 0;
};
