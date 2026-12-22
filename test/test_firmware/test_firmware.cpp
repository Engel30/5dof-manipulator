// Logica del firmware (Controller, Commander, Protocol, Pca9685) contro un PCA9685 simulato. pio test -e native
#include <unity.h>

#include <memory>
#include <string>

#include "Commander.h"
#include "Installation.h"
#include "Preferences.h"
#include "Pwm.h"
#include "Wire.h"

// Un avvio dell'ESP. Il PCA9685 e la NVS vivono fuori, cosi' si puo' riavviare solo l'ESP.
struct FirmwareTest {
    Controller ctl;
    Commander com;
    std::string last;

    explicit FirmwareTest(const char* token = "") {
        current = this;
        hal::ms = hal::ms + 1000;
        const StoredPose stored = Commander::loadPose();
        ctl.begin(stored.deg, stored.moving ? "moto interrotto" : "");
        com.begin(ctl, stored, token, [this](Origin, const char* s, size_t n) { last.assign(s, n); });
    }
    ~FirmwareTest() {
        delete ctl.orders_;
        delete com.jobs_;
        current = nullptr;
    }

    static FirmwareTest* current;
    // Il tempo avanza a millisecondi e ogni 20 gira il controllo, anche mentre il worker aspetta
    static void sleep(uint32_t ms) {
        while (ms--) {
            hal::ms = hal::ms + 1;
            if (hal::ms % 20 == 0 && current) current->ctl.tick(hal::ms);
        }
    }
    void work() {
        Commander::Job job;
        while (xQueueReceive(com.jobs_, &job, 0) == pdTRUE) com.process(job);
        if (com.diagPending_) com.sendDiagnostics();
        com.savePoseIfIdle();
    }
    void run(uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 20) { work(); sleep(20); }
        work();
    }
    void post(const std::string& json) { com.receive(json.data(), json.size(), 0); }
    std::string send(const std::string& json) {
        last.clear();
        post(json);
        if (last.empty()) work();
        return last;
    }
    bool ok(const std::string& json) { return has(send(json), "\"ok\":true"); }
    static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
    Snapshot s() { return ctl.snapshot(); }
    float pos(int i) { return s().joints[i].position(); }
    bool is(State st) { return s().state == st; }
    void arm() {
        TEST_ASSERT_TRUE(ok("{\"cmd\":\"arm\",\"confirm\":true}"));
        run(2200);
        TEST_ASSERT_TRUE(is(State::Ready));
    }
    bool track(float a) {
        char b[96];
        snprintf(b, sizeof(b), "{\"cmd\":\"track\",\"angles\":[%g,180,10,90,90]}", a);
        return ok(b);
    }
    Commander::Job job(const char* json) {
        Commander::Job j{protocol::Command(), 0, ctl.epoch(), millis(), 0};
        TEST_ASSERT_NULL(protocol::parse(json, strlen(json), j.cmd));
        return j;
    }
};
FirmwareTest* FirmwareTest::current = nullptr;
using FW = FirmwareTest;

static std::unique_ptr<FakePca> pca;

void setUp() {
    pca.reset(new FakePca);
    Wire.pca = pca.get();
    hal::nvs.clear();
    hal::nvsWrites = 0;
    hal::button = false;
    hal::sleep = FirmwareTest::sleep;
}
void tearDown() {}

static int lit() {
    int n = 0;
    for (int i = 0; i < 16; i++) n += pca->pulsing(i);
    return n;
}

// ---------------------------------------------------------------- protocollo

static const char* parseError(const std::string& s) {
    static protocol::Command c;
    return protocol::parse(s.data(), s.size(), c);
}

static void test_parser_rejects() {
    for (const char* s : {
             "", "{}", "[]", "5", "null", "{\"cmd\":5}", "{\"cmd\":null}", "{\"cmd\":\"boh\"}", "{\"cmd\":\"move\"}",
             "{\"cmd\":\"move\",\"id\":5,\"angle\":3}", "{\"cmd\":\"move\",\"id\":-1,\"angle\":3}",
             "{\"cmd\":\"move\",\"id\":\"1\",\"angle\":3}", "{\"cmd\":\"move\",\"id\":1,\"angle\":NaN}",
             "{\"cmd\":\"move\",\"id\":1,\"angle\":1e999}", "{\"cmd\":\"move\",\"id\":1,\"angle\":181}",
             "{\"cmd\":\"pose\",\"angles\":[1,2,3,4]}", "{\"cmd\":\"pose\",\"angles\":[1,2,3,4,5,6]}",
             "{\"cmd\":\"pose\",\"angles\":[1,2,null,4,5]}", "{\"cmd\":\"pose\",\"angles\":\"12345\"}",
             "{\"cmd\":\"home\",\"speed\":0}", "{\"cmd\":\"home\",\"speed\":2}", "{\"cmd\":\"home\",\"speed\":\"x\"}",
             "{\"cmd\":\"home\",\"req\":\"x\"}", "{\"cmd\":\"home\",\"seen\":-1}", "{\"cmd\":\"arm\",\"confirm\":1}",
             "{\"cmd\":\"ik\",\"x\":1,\"y\":2}", "{\"cmd\":\"lookat\",\"x\":1,\"y\":2,\"z\":1e9}", "[[[[[[1]]]]]]"})
        TEST_ASSERT_NOT_NULL_MESSAGE(parseError(s), s);
    TEST_ASSERT_NOT_NULL(parseError(std::string(600, ' ')));
    TEST_ASSERT_NULL(parseError("{\"cmd\":\"hold\",\"req\":\"x\",\"speed\":9}"));  // hold passa comunque
}

static void test_token_and_host() {
    using namespace protocol;
    TEST_ASSERT_TRUE(tokenValid("", "qualsiasi"));
    TEST_ASSERT_TRUE(tokenValid("abc", "abc"));
    for (const char* t : {"", "ab", "abcd", "abd"}) TEST_ASSERT_FALSE(tokenValid("abc", t));
    for (const char* h : {"10.0.0.7", "10.0.0.7:80", "Braccio.local"}) TEST_ASSERT_TRUE(hostAllowed(h, "10.0.0.7", "braccio.local"));
    for (const char* h : {"", ":80", "10.0.0.77", "10.0.0.7:81", "evil.com", "braccio.local.evil.com"})
        TEST_ASSERT_FALSE(hostAllowed(h, "10.0.0.7", "braccio.local"));
}

static void test_pwm_round_trip() {
    for (const auto& j : arm::JOINTS)
        for (float a = 0; a <= 180; a += 0.25f) {
            const uint16_t n = pwm::usToCount(pwm::angleToUs(j, a));
            const float back = pwm::clampf(pwm::countToAngle(j, n), j.minDeg, j.maxDeg);
            TEST_ASSERT_EQUAL(n, pwm::usToCount(pwm::angleToUs(j, back)));
            TEST_ASSERT_FLOAT_WITHIN(0.3f, a, back);
        }
}

// Stessi impulsi del codice STM32 con cui sono stati misurati gli angoli: conteggi 102-511, prescale 122.
static void test_pwm_matches_original_calibration() {
    for (float a = 0; a <= 180; a += 10) {
        const float original = (a * (511.9f - 102.4f) / 180.0f + 102.4f) * 123.0f;
        const float now = pwm::usToCount(pwm::angleToUs(arm::JOINTS[1], a)) * (pwm::PRESCALE + 1.0f);
        TEST_ASSERT_FLOAT_WITHIN(original * 0.015f, original, now);
    }
}

static void test_token_required() {
    FW f("segreto");
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"hold\"}"));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"status\"}"), "\"auth\":true"));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\",\"confirm\":true}"), "auth_required"));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"release\",\"token\":\"no\"}"), "auth_required"));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"arm\",\"confirm\":true,\"token\":\"segreto\"}"));
}

static void test_stale_commands() {
    FW f;
    f.arm();
    auto home = [&](uint32_t seen) { return "{\"cmd\":\"home\",\"seen\":" + std::to_string(seen) + "}"; };
    TEST_ASSERT_TRUE(f.ok(home(millis() - 500)));
    TEST_ASSERT_FALSE(f.ok(home(millis() - 2500)));
    TEST_ASSERT_FALSE(f.ok(home(millis() + 50000)));  // visto prima di un riavvio
    f.post("{\"cmd\":\"home\"}");
    FW::sleep(2500);  // worker occupato
    f.work();
    TEST_ASSERT_TRUE(FW::has(f.last, "\"ok\":false"));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"release\",\"seen\":1}"));
}

// ---------------------------------------------------------------- armamento e posa nota

static void test_arm_sequence_and_confirm() {
    FW f;
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    const std::string r = f.send("{\"cmd\":\"arm\"}");
    TEST_ASSERT_TRUE(FW::has(r, "\"confirm_required\":true"));
    TEST_ASSERT_TRUE(FW::has(r, "\"angles\":[90.0,180.0,10.0,90.0,90.0]"));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"arm\",\"confirm\":true}"));
    f.run(40);
    TEST_ASSERT_EQUAL(1, lit());
    f.run(400);
    TEST_ASSERT_EQUAL(2, lit());
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"home\"}"));
    // hold sospende, arm riprende senza nuova conferma
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"hold\"}"));
    f.run(1000);
    TEST_ASSERT_EQUAL(2, lit());
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"home\"}"));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"arm\"}"));
    f.run(2200);
    TEST_ASSERT_TRUE(f.is(State::Ready));
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_TRUE(f.s().poseKnown);
    TEST_ASSERT_EQUAL(307, pca->count(7));  // 90 gradi = 1500 us
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"release\"}"));
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    TEST_ASSERT_FALSE(f.s().poseKnown);
}

static void test_simulation_leaves_real_pose_alone() {
    pca->answers = false;
    FW f;
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "\"sim\":true"));
    f.run(2200);
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}"));
    f.run(3000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 130, f.pos(0));
    pca->answers = true;
    f.run(3000);
    TEST_ASSERT_EQUAL(0, pca->writes);
    f.send("{\"cmd\":\"release\"}");
    f.run(32000);
    TEST_ASSERT_EQUAL_FLOAT(90, f.pos(0));
    TEST_ASSERT_EQUAL(0, hal::nvsWrites);
    TEST_ASSERT_TRUE(f.s().driver);
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
}

// Il PCA compare fra la risposta "simulazione" e l'esecuzione: non deve armare davvero senza conferma
static void test_no_real_arm_without_confirm() {
    FW f;
    Order o;
    o.type = Order::Type::Arm;
    o.epoch = f.ctl.epoch();
    TEST_ASSERT_TRUE(f.ctl.post(o));
    f.run(100);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
}

static void test_nvs_marker() {
    {
        FW f;
        f.arm();
        TEST_ASSERT_EQUAL(0, hal::nvsWrites);
        TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":120}"));
        TEST_ASSERT_EQUAL(1, hal::nvsWrites);
        f.run(500);
        TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}"));
        TEST_ASSERT_EQUAL(1, hal::nvsWrites);  // una sola scrittura per serie di moti
        TEST_ASSERT_TRUE(Commander::loadPose().moving);
        TEST_ASSERT_EQUAL_FLOAT(90, Commander::loadPose().deg[0]);
        f.run(35000);
        TEST_ASSERT_EQUAL(2, hal::nvsWrites);
        const StoredPose p = Commander::loadPose();
        TEST_ASSERT_TRUE(p.valid && !p.moving);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 130, p.deg[0]);
        f.run(60000);
        TEST_ASSERT_EQUAL(2, hal::nvsWrites);
    }
    pca->reset();  // corrente mancata a braccio fermo: propone la posa salvata, ma non la da' per certa
    {
        FW f;
        TEST_ASSERT_FALSE(f.s().poseKnown);
        TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "\"angles\":[130.0,"));
        f.arm();
        f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":60}");
    }
    pca->reset();  // corrente mancata in moto: propone il riposo
    FW f;
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "\"angles\":[90.0,"));
    TEST_ASSERT_EQUAL_STRING("moto interrotto", f.s().warning);
}

// ---------------------------------------------------------------- moto

static void test_moves_merge_and_reject_paths() {
    FW f;
    f.arm();
    f.post("{\"cmd\":\"move\",\"id\":0,\"angle\":100}");
    f.post("{\"cmd\":\"move\",\"id\":3,\"angle\":80}");
    f.run(3000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100, f.pos(0));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 80, f.pos(3));
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"ik\",\"x\":120,\"y\":0,\"z\":-30}"));
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"ik\",\"x\":5000,\"y\":0,\"z\":0}"));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100, f.pos(0));
}

static void test_rest_is_free() {
    float rest[5];
    for (int i = 0; i < 5; i++) rest[i] = arm::JOINTS[i].restDeg;
    TEST_ASSERT_GREATER_THAN_FLOAT(5.0f, site::workspace().clearance(rest));
}

static void test_hold() {
    FW f;
    f.arm();
    // ordine ancora in coda
    f.post("{\"cmd\":\"move\",\"id\":0,\"angle\":20}");
    f.ctl.requestHold();
    f.work();
    TEST_ASSERT_TRUE(FW::has(f.last, "annullato"));
    f.run(300);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 90, f.pos(0));
    // in corsa: tutti i giunti sulla retta che stavano percorrendo
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"pose\",\"angles\":[150,180,10,60,120]}"));
    f.run(700);
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"hold\"}"));
    f.run(1500);
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_FALSE(f.s().moving);
    const float t = (f.pos(0) - 90) / 60;
    TEST_ASSERT_TRUE(t > 0.05f && t < 0.95f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 90 - 30 * t, f.pos(3));
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 90 + 30 * t, f.pos(4));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"home\"}"));
}

static void test_hold_button() {
    FW f;
    f.arm();
    f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}");
    f.run(300);
    hal::button = true;
    f.run(1000);
    TEST_ASSERT_TRUE(f.is(State::Holding));
    const float p = f.pos(0);
    f.send("{\"cmd\":\"move\",\"id\":0,\"angle\":130}");
    f.run(500);
    TEST_ASSERT_EQUAL_FLOAT(p, f.pos(0));
}

static void test_track_watchdog_and_hold() {
    FW f;
    f.arm();
    for (int i = 0; i < 20; i++) {
        TEST_ASSERT_TRUE(f.track(90.0f + i));
        f.run(40);
    }
    TEST_ASSERT_TRUE(f.is(State::Ready));
    f.send("{\"cmd\":\"hold\"}");
    for (int i = 0; i < 40; i++) {
        TEST_ASSERT_FALSE(f.track(120));
        f.run(40);
    }
    TEST_ASSERT_TRUE(f.is(State::Holding));
    f.run(1100);
    TEST_ASSERT_TRUE(f.track(110));
    f.run(100);
    TEST_ASSERT_TRUE(f.is(State::Ready));
    f.run(600);
    TEST_ASSERT_TRUE(f.is(State::Holding));
}

// Un ordine verificato da una posizione che non e' piu' quella reale non parte
static void test_drifted_order_is_discarded() {
    FW f;
    f.arm();
    Order o;
    o.epoch = f.ctl.epoch();
    o.seq = 1;
    for (int i = 0; i < 5; i++) o.from[i] = o.target[i] = f.pos(i);
    o.from[0] += 4;
    o.target[0] = 40;
    TEST_ASSERT_TRUE(f.ctl.post(o));
    FW::sleep(40);
    TEST_ASSERT_TRUE(f.s().doneResult == OrderResult::Drifted);
    f.run(500);
    TEST_ASSERT_EQUAL_FLOAT(90, f.pos(0));
}

// La traiettoria accettata, eseguita davvero, non deve mai entrare in una zona vietata: anche con ordini dati in corsa
static void test_accepted_motions_stay_clear() {
    FW f;
    f.arm();
    const arm::Workspace ws = site::workspace();
    uint32_t seed = 7;
    auto rnd = [&](float lo, float hi) {
        seed = seed * 1103515245u + 12345u;
        return lo + (hi - lo) * static_cast<float>((seed >> 16) & 0x7FFF) / 32767.0f;
    };
    int accepted = 0;
    float worst = 1e9f;
    for (int n = 0; n < 400; n++) {
        char b[160];
        const char* cmd = n % 3 == 0 ? "track" : "pose";
        snprintf(b, sizeof(b), "{\"cmd\":\"%s\",\"angles\":[%.1f,%.1f,%.1f,%.1f,%.1f]}", cmd, rnd(0, 180), rnd(60, 180),
                 rnd(0, 120), rnd(0, 180), rnd(0, 180));
        accepted += f.ok(b);
        const int ticks = static_cast<int>(rnd(1, 90));
        for (int i = 0; i < ticks; i++) {
            FW::sleep(20);
            float deg[5];
            for (int j = 0; j < 5; j++) deg[j] = f.pos(j);
            worst = std::fmin(worst, ws.clearance(deg));
        }
    }
    printf("moti accettati %d su 400, distanza minima %.1f mm\n", accepted, static_cast<double>(worst));
    TEST_ASSERT_GREATER_THAN(40, accepted);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, worst);
}

// ---------------------------------------------------------------- guasti del bus e riavvii

static void test_bus_loss_keeps_arm_up() {
    FW f;
    f.arm();
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}"));
    f.run(400);
    pca->answers = false;
    const int held = pca->count(7);
    f.run(20000);
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_TRUE(f.s().busLost());
    TEST_ASSERT_TRUE(strlen(f.s().warning) > 0);
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"home\"}"), "non risponde"));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "non risponde"));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"hold\"}"));
    pca->answers = true;
    f.run(3000);
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_EQUAL(held, pca->count(7));  // nessun moto automatico
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_FALSE(f.s().busLost());
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"home\"}"));
    f.run(3000);
    TEST_ASSERT_EQUAL(307, pca->count(7));
}

static void test_single_glitch_is_ignored() {
    FW f;
    f.arm();
    f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}");
    for (int i = 0; i < 20; i++) {
        pca->glitches = 1;
        f.run(100);
    }
    TEST_ASSERT_TRUE(f.is(State::Ready));
    f.run(1500);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 130, f.pos(0));
}

// Il chip risponde ai controlli ma non accetta scritture: non deve oscillare fra guasto e normalita' muovendosi a scatti
static void test_reads_ok_writes_fail() {
    FW f;
    f.arm();
    f.ok("{\"cmd\":\"move\",\"id\":0,\"angle\":130}");
    f.run(300);
    for (int i = 0; i < 50; i++) {  // risponde per 4 transazioni (le letture di check), poi tace
        pca->answers = true;
        pca->failAfter = 4;
        f.run(200);
        TEST_ASSERT_TRUE(f.is(State::Holding));
    }
    TEST_ASSERT_TRUE(f.s().busLost());
    pca->failAfter = -1;
    pca->answers = true;
    f.run(500);
    TEST_ASSERT_FALSE(f.s().busLost());
}

static void test_bus_lost_while_arming() {
    FW f;
    f.ok("{\"cmd\":\"arm\",\"confirm\":true}");
    f.run(100);
    TEST_ASSERT_EQUAL(1, lit());
    pca->answers = false;
    f.run(3000);
    pca->answers = true;
    f.run(500);
    TEST_ASSERT_EQUAL(1, lit());
    TEST_ASSERT_EQUAL(1, f.s().powered);
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"arm\"}"));
    f.run(2200);
    TEST_ASSERT_TRUE(f.is(State::Ready));
}

static void test_release_without_bus() {
    FW f;
    f.arm();
    pca->answers = false;
    f.run(1500);
    std::string r = f.send("{\"cmd\":\"release\"}");
    TEST_ASSERT_TRUE(FW::has(r, "\"ok\":true") && FW::has(r, "\"pending\":true"));
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_TRUE(f.is(State::Holding));
    // Ferma annulla il release in attesa
    f.send("{\"cmd\":\"hold\"}");
    f.run(100);
    TEST_ASSERT_FALSE(f.s().releasePending);
    pca->answers = true;
    f.run(1000);
    TEST_ASSERT_EQUAL(5, lit());
    // senza ripensamenti si completa al ritorno, anche se l'ultima parola era con il bus gia' perso
    pca->answers = false;
    r = f.send("{\"cmd\":\"release\"}");
    TEST_ASSERT_TRUE(FW::has(r, "\"pending\":true"));
    pca->answers = true;
    f.run(500);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    TEST_ASSERT_FALSE(f.s().poseKnown);
}

static void test_chip_reset_is_a_fault() {
    FW f;
    f.arm();
    pca->reset();
    f.run(1200);
    TEST_ASSERT_TRUE(f.is(State::Fault));
    f.run(5000);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Fault));
    TEST_ASSERT_FALSE(f.s().poseKnown);
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "confirm_required"));
    f.arm();
    // resettato mentre il bus era assente
    pca->answers = false;
    f.run(1500);
    pca->reset();
    pca->answers = true;
    f.run(500);
    TEST_ASSERT_TRUE(f.is(State::Fault));
}

static void test_esp_reboot_adopts_pose() {
    {
        FW f;
        f.arm();
        f.ok("{\"cmd\":\"pose\",\"angles\":[130,170,20,60,120]}");
        f.run(1000);  // a meta' strada
    }
    uint8_t before[256];
    memcpy(before, pca->r, 256);
    const int writes = pca->writes;
    FW f;
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_TRUE(f.s().poseKnown);
    f.run(3000);
    TEST_ASSERT_EQUAL(writes, pca->writes);
    TEST_ASSERT_EQUAL_MEMORY(before, pca->r, 256);
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"home\"}"));
    f.run(40);
    TEST_ASSERT_INT_WITHIN(4, before[8 + 28] | (before[9 + 28] & 15) << 8, pca->count(7));  // riparte da li'
    f.run(4000);
    TEST_ASSERT_EQUAL_FLOAT(90, f.pos(0));
}

static void test_esp_reboot_while_arming() {
    {
        FW f;
        f.ok("{\"cmd\":\"arm\",\"confirm\":true}");
        f.run(500);
    }
    TEST_ASSERT_EQUAL(2, lit());
    FW f;
    TEST_ASSERT_TRUE(f.is(State::Holding));
    TEST_ASSERT_EQUAL(2, lit());
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"home\"}"));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"arm\"}"), "confirm_required"));
    f.arm();
    TEST_ASSERT_EQUAL(5, lit());
}

// ESP riavviato con il cavo dati staccato: quando torna si riprende la posa, non si spegne
static void test_late_adoption() {
    { FW f; f.arm(); }
    pca->answers = false;
    FW f;
    f.run(12000);
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    pca->answers = true;
    f.run(1200);
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_TRUE(f.is(State::Holding));
}

static void test_foreign_configuration_is_switched_off() {
    { FW f; f.arm(); }
    pca->r[9 + 4 * 7] = 0x0F;  // impulso che questo firmware non genererebbe mai
    FW f;
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    TEST_ASSERT_EQUAL(0, lit());
}

static void test_diagnostics() {
    pca->powered = false;
    FW f;
    f.send("{\"cmd\":\"diag\",\"req\":4}");
    f.run(1000);
    TEST_ASSERT_TRUE(FW::has(f.last, "\"req\":4") && FW::has(f.last, "SDA e SCL basse"));
    pca->powered = true;
    pca->answers = false;
    f.send("{\"cmd\":\"diag\"}");
    f.run(1000);
    TEST_ASSERT_TRUE(FW::has(f.last, "\"pulldown_now\":{\"sda\":true,\"scl\":true}"));
    pca->answers = true;
    f.run(1200);
    f.arm();
    f.send("{\"cmd\":\"diag\"}");
    f.run(1000);
    TEST_ASSERT_TRUE(FW::has(f.last, "\"found\":[\"0x40\"]") && FW::has(f.last, "\"pulldown_now\":null"));
    TEST_ASSERT_EQUAL(5, lit());
}

// ---------------------------------------------------------------- prova al banco

static std::string bench(int id, float us, bool confirm = false) {
    return "{\"cmd\":\"bench\",\"id\":" + std::to_string(id) + ",\"us\":" + std::to_string(us) + (confirm ? ",\"confirm\":true}" : "}");
}
static int benchCount(int ch) { return pca->count(ch) - (pca->r[6 + 4 * ch] | pca->r[7 + 4 * ch] << 8); }

static void test_bench_moves_one_servo_in_steps() {
    FW f;
    TEST_ASSERT_TRUE(FW::has(f.send(bench(1, 1500)), "confirm_required"));
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.ok(bench(1, 1500, true)));  // il primo ordine accende sempre nella posa di riposo
    f.run(100);
    TEST_ASSERT_EQUAL(1, lit());
    const int ch = arm::JOINTS[1].channel;
    TEST_ASSERT_TRUE(pca->pulsing(ch));
    TEST_ASSERT_EQUAL(pwm::usToCount(2500), benchCount(ch));
    TEST_ASSERT_TRUE(FW::has(f.send("{\"cmd\":\"status\"}"), "\"state\":\"bench\"") && FW::has(f.last, "\"bench\":{\"id\":1,\"us\":2500}"));

    TEST_ASSERT_FALSE(f.ok(bench(1, 2350)));
    TEST_ASSERT_FALSE(f.ok(bench(1, 499)));
    TEST_ASSERT_FALSE(f.ok(bench(2, 1500, true)));
    for (const char* c : {"{\"cmd\":\"arm\",\"confirm\":true}", "{\"cmd\":\"home\"}", "{\"cmd\":\"move\",\"id\":1,\"angle\":90}"})
        TEST_ASSERT_FALSE_MESSAGE(f.ok(c), c);
    TEST_ASSERT_EQUAL(1, lit());

    TEST_ASSERT_TRUE(f.ok(bench(1, 2400)));
    f.run(100);  // rampa: 300 us/s
    TEST_ASSERT_INT_WITHIN(6, pwm::usToCount(2470), benchCount(ch));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"hold\"}"));
    f.run(40);
    const int stopped = benchCount(ch);
    f.run(500);
    TEST_ASSERT_EQUAL(stopped, benchCount(ch));
    TEST_ASSERT_TRUE(f.is(State::Bench));
    for (float us = 2400; us >= 1900; us -= 100) { TEST_ASSERT_TRUE(f.ok(bench(1, us))); f.run(500); }
    TEST_ASSERT_EQUAL(pwm::usToCount(1900), benchCount(ch));
    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"bench\",\"id\":1}"));  // senza us: ritorno alla posa di riposo
    f.run(2200);
    TEST_ASSERT_EQUAL(pwm::usToCount(2500), benchCount(ch));

    TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"release\"}"));
    f.run(40);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    TEST_ASSERT_FALSE(f.s().poseKnown);
    f.arm();  // e poi l'accensione normale funziona come prima
    TEST_ASSERT_EQUAL(5, lit());
    TEST_ASSERT_FALSE(f.ok(bench(1, 1500, true)));
}

static void test_bench_switches_off_when_abandoned() {
    FW f;
    TEST_ASSERT_TRUE(f.ok(bench(4, 1500, true)));
    f.run(50000);
    TEST_ASSERT_EQUAL(1, lit());
    TEST_ASSERT_TRUE(f.ok(bench(4, 1500)));  // ogni comando rinnova il minuto
    f.run(50000);
    TEST_ASSERT_EQUAL(1, lit());
    f.run(11000);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
}

static void test_bench_esp_reboot_switches_off() {
    {
        FW f;
        TEST_ASSERT_TRUE(f.ok(bench(0, 1500, true)));
        f.run(100);
        TEST_ASSERT_EQUAL(1, lit());
    }
    FW f;
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
}

static void test_bench_bus_lost() {
    FW f;
    TEST_ASSERT_TRUE(f.ok(bench(0, 1500, true)));
    f.run(100);
    pca->answers = false;
    f.run(1500);
    TEST_ASSERT_TRUE(f.s().releasePending);
    f.send("{\"cmd\":\"hold\"}");  // qui non deve annullare lo spegnimento
    f.run(100);
    TEST_ASSERT_FALSE(f.ok("{\"cmd\":\"arm\",\"confirm\":true}"));
    pca->answers = true;
    f.run(500);
    TEST_ASSERT_EQUAL(0, lit());
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
    // chip riavviato: impulsi gia' spariti
    TEST_ASSERT_TRUE(f.ok(bench(0, 1500, true)));
    f.run(100);
    pca->reset();
    f.run(1500);
    TEST_ASSERT_TRUE(f.is(State::Fault));
    TEST_ASSERT_EQUAL(0, lit());
}

static void test_bench_needs_the_driver() {
    pca->answers = false;
    FW f;
    TEST_ASSERT_FALSE(f.ok(bench(0, 1500, true)));
    TEST_ASSERT_TRUE(f.is(State::Disarmed));
}

static void test_bench_starts_from_rest_pose() {
    const int expected[] = {1500, 2500, 611, 1500, 1500};  // 90, 180, 10, 90, 90 gradi
    for (int i = 0; i < arm::NUM_JOINTS; i++) {
        FW f;
        TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"bench\",\"confirm\":true,\"id\":" + std::to_string(i) + "}"));
        f.run(60);
        TEST_ASSERT_EQUAL(1, lit());
        TEST_ASSERT_EQUAL(pwm::usToCount(expected[i]), benchCount(arm::JOINTS[i].channel));
        TEST_ASSERT_TRUE(f.ok("{\"cmd\":\"release\"}"));
        f.run(40);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_parser_rejects);
    RUN_TEST(test_token_and_host);
    RUN_TEST(test_pwm_round_trip);
    RUN_TEST(test_pwm_matches_original_calibration);
    RUN_TEST(test_token_required);
    RUN_TEST(test_stale_commands);
    RUN_TEST(test_arm_sequence_and_confirm);
    RUN_TEST(test_simulation_leaves_real_pose_alone);
    RUN_TEST(test_no_real_arm_without_confirm);
    RUN_TEST(test_nvs_marker);
    RUN_TEST(test_moves_merge_and_reject_paths);
    RUN_TEST(test_rest_is_free);
    RUN_TEST(test_hold);
    RUN_TEST(test_hold_button);
    RUN_TEST(test_track_watchdog_and_hold);
    RUN_TEST(test_drifted_order_is_discarded);
    RUN_TEST(test_accepted_motions_stay_clear);
    RUN_TEST(test_bus_loss_keeps_arm_up);
    RUN_TEST(test_single_glitch_is_ignored);
    RUN_TEST(test_reads_ok_writes_fail);
    RUN_TEST(test_bus_lost_while_arming);
    RUN_TEST(test_release_without_bus);
    RUN_TEST(test_chip_reset_is_a_fault);
    RUN_TEST(test_esp_reboot_adopts_pose);
    RUN_TEST(test_esp_reboot_while_arming);
    RUN_TEST(test_late_adoption);
    RUN_TEST(test_foreign_configuration_is_switched_off);
    RUN_TEST(test_diagnostics);
    RUN_TEST(test_bench_moves_one_servo_in_steps);
    RUN_TEST(test_bench_starts_from_rest_pose);
    RUN_TEST(test_bench_switches_off_when_abandoned);
    RUN_TEST(test_bench_esp_reboot_switches_off);
    RUN_TEST(test_bench_bus_lost);
    RUN_TEST(test_bench_needs_the_driver);
    return UNITY_END();
}
