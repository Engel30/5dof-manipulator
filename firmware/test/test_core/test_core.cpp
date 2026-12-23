// Test del nucleo su PC. Con PlatformIO: pio test -e native
// A mano: g++ -std=c++17 -Ilib/arm_core/src -I<unity> test/test_core/test_core.cpp lib/arm_core/src/*.cpp <unity>/unity.c
#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "JointMotion.h"
#include "Kinematics.h"
#include "Workspace.h"

using namespace arm;

void setUp() {}
void tearDown() {}

namespace {

constexpr float DT = CONTROL_DT;
const float REST[NUM_JOINTS] = {90, 180, 10, 90, 90};

std::mt19937 rng(1);
float uniform(float lo, float hi) { return std::uniform_real_distribution<float>(lo, hi)(rng); }
void randomPose(float* deg) {
    for (int i = 0; i < NUM_JOINTS; i++) deg[i] = uniform(JOINTS[i].minDeg, JOINTS[i].maxDeg);
}
Vec3 minus(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
float dotp(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float length(const Vec3& a) { return std::sqrt(dotp(a, a)); }
bool insideLimits(const float* deg) {
    for (int i = 0; i < NUM_JOINTS; i++)
        if (!(deg[i] >= JOINTS[i].minDeg && deg[i] <= JOINTS[i].maxDeg)) return false;
    return true;
}
void report(const char* text) { TEST_MESSAGE(text); }

JointMotion makeJoint(int i, float start) {
    JointMotion j;
    j.configure(JOINTS[i].minDeg, JOINTS[i].maxDeg, JOINTS[i].maxVel, JOINTS[i].maxAcc);
    j.reset(start);
    return j;
}

// Avanza di un passo e verifica i limiti sulla POSIZIONE prodotta, non su velocity(): e' quella che va al servo.
struct Checker {
    float lastPos, lastVel = 0, worstVel = 0, worstAcc = 0;
    bool inside = true;
    explicit Checker(const JointMotion& j) : lastPos(j.position()) {}
    void step(JointMotion& j, float lo, float hi) {
        const float p = j.step(DT);
        const float v = (p - lastPos) / DT;
        worstVel = std::max(worstVel, std::fabs(v) / j.maxVel());
        worstAcc = std::max(worstAcc, std::fabs(v - lastVel) / DT / j.maxAcc());
        inside = inside && p >= lo && p <= hi;
        lastPos = p;
        lastVel = v;
    }
    // Tolleranza: a 180 gradi un float ha passo 1.5e-5, cioe' ~0.1 gradi/s^2 su due differenze; piu' lo snap di 2e-4
    void check(const char* what) const {
        TEST_ASSERT_TRUE_MESSAGE(inside, what);
        TEST_ASSERT_TRUE_MESSAGE(worstVel <= 1.002f, what);
        TEST_ASSERT_TRUE_MESSAGE(worstAcc <= 1.05f, what);
    }
};

// ---------------------------------------------------------------- moto

void test_motion_reaches_target_without_overshoot() {
    for (int t = 0; t < 2000; t++) {
        const int i = t % NUM_JOINTS;
        const float from = uniform(0, 180), to = uniform(0, 180);
        JointMotion j = makeJoint(i, from);
        if (t % 2) j.setScale(uniform(0.05f, 1), uniform(0.05f, 1));
        Checker c(j);
        j.setTarget(to);
        const float dir = to >= from ? 1.0f : -1.0f;
        float prev = from;
        int steps = 0;
        while (!j.settled() && steps < 50000) {
            c.step(j, 0, 180);
            TEST_ASSERT_TRUE(dir * (j.position() - prev) >= 0);           // mai indietro
            TEST_ASSERT_TRUE(dir * (j.position() - to) <= 0);             // mai oltre
            prev = j.position();
            steps++;
        }
        c.check("spostamento singolo");
        TEST_ASSERT_TRUE(j.settled());
        TEST_ASSERT_EQUAL_FLOAT(to, j.position());
        if (t % 2 == 0) {  // a scala piena deve anche essere veloce quanto promesso da duration()
            const float ideal = JointMotion::duration(to - from, j.maxVel(), j.maxAcc());
            TEST_ASSERT_FLOAT_WITHIN(3 * DT, ideal, static_cast<float>(steps) * DT);
        }
        for (int k = 0; k < 50; k++) TEST_ASSERT_EQUAL_FLOAT(to, j.step(DT));  // fermo e senza vibrazione
    }
}

void test_motion_limits_with_random_commands() {
    for (int run = 0; run < 200; run++) {
        const int i = run % NUM_JOINTS;
        JointMotion j = makeJoint(i, uniform(0, 180));
        Checker c(j);
        const int every = run % 4 == 0 ? 1 : 1 + run % 60;  // anche un target nuovo a ogni passo
        for (int k = 0; k < 3000; k++) {
            if (k % every == 0) {
                // Estremi frequenti: e' li' che si misura la frenata prima dei limiti
                const float pick = uniform(0, 1);
                j.setTarget(pick < 0.3f ? 1000.0f : (pick < 0.6f ? -1000.0f : uniform(0, 180)));
            }
            if (uniform(0, 1) < 0.05f) j.setScale(uniform(0, 1), uniform(0, 1));
            if (uniform(0, 1) < 0.01f) j.hold();
            c.step(j, 0, 180);
        }
        c.check("comandi casuali");
    }
}

void test_motion_scale_drop_near_limit() {
    // Lanciato verso il fine corsa a piena velocita', poi scale minime a ogni possibile distanza
    for (int cut = 1; cut < 200; cut++) {
        JointMotion j = makeJoint(3, 60);
        Checker c(j);
        j.setTarget(180);
        for (int k = 0; k < cut; k++) c.step(j, 0, 180);
        j.setScale(0.01f, 0.0001f);
        for (int k = 0; k < 300; k++) c.step(j, 0, 180);
        c.check("scale ridotte in corsa");
        TEST_ASSERT_TRUE(std::fabs(j.velocity()) <= 0.011f * j.maxVel());
    }
}

void test_motion_reversal() {
    JointMotion j = makeJoint(0, 20);
    Checker c(j);
    j.setTarget(160);
    for (int k = 0; k < 60; k++) c.step(j, 0, 180);
    const float v = j.velocity(), p = j.position();
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 60, v);
    j.setTarget(20);
    float peak = p;
    for (int k = 0; k < 400; k++) {
        c.step(j, 0, 180);
        peak = std::max(peak, j.position());
    }
    c.check("inversione");
    TEST_ASSERT_TRUE(peak - p <= v * v / (2 * j.maxAcc()));
    TEST_ASSERT_TRUE(j.settled());
    TEST_ASSERT_EQUAL_FLOAT(20, j.position());
}

void test_motion_hold() {
    JointMotion j = makeJoint(0, 20);
    j.setTarget(160);
    j.setScale(1, 0.3f);
    for (int k = 0; k < 120; k++) j.step(DT);
    const float v = j.velocity(), p = j.position();
    TEST_ASSERT_TRUE(v > 50);
    Checker c(j);
    c.lastVel = v;
    j.hold();
    TEST_ASSERT_FALSE(j.settled());
    int steps = 0;
    float prev = p;
    while (!j.settled() && steps < 1000) {
        c.step(j, 0, 180);
        TEST_ASSERT_TRUE(j.position() >= prev);
        prev = j.position();
        steps++;
    }
    c.check("hold");
    TEST_ASSERT_TRUE(static_cast<float>(steps) * DT <= v / j.maxAcc() + 2 * DT);  // accelerazione piena, non 0.3
    TEST_ASSERT_EQUAL_FLOAT(j.position(), j.target());
    // Dopo hold un nuovo target riparte
    TEST_ASSERT_TRUE(j.setTarget(90));
    for (int k = 0; k < 1000; k++) j.step(DT);
    TEST_ASSERT_EQUAL_FLOAT(90, j.position());
}

void test_motion_rejects_non_finite() {
    JointMotion j = makeJoint(0, 90);
    j.setTarget(100);
    TEST_ASSERT_FALSE(j.setTarget(NAN));
    TEST_ASSERT_FALSE(j.setTarget(INFINITY));
    TEST_ASSERT_FALSE(j.setTarget(-INFINITY));
    TEST_ASSERT_EQUAL_FLOAT(100, j.target());
    j.setScale(NAN, 1);
    j.reset(NAN);
    j.step(NAN);
    j.step(-1);
    j.step(0);
    TEST_ASSERT_EQUAL_FLOAT(90, j.position());
    TEST_ASSERT_TRUE(std::fabs(j.step(100.0f) - 90) < 1);  // stallo del loop: nessun salto
    for (int k = 0; k < 500; k++) j.step(DT);
    TEST_ASSERT_EQUAL_FLOAT(100, j.position());
}

void test_motion_irregular_dt_stays_inside() {
    for (int run = 0; run < 100; run++) {
        JointMotion j = makeJoint(run % NUM_JOINTS, 90);
        for (int k = 0; k < 2000; k++) {
            if (k % 150 == 0) j.setTarget(k % 300 ? 0.0f : 180.0f);
            const float p = j.step(uniform(0.001f, 0.06f));
            TEST_ASSERT_TRUE(p >= 0 && p <= 180);
            TEST_ASSERT_TRUE(std::fabs(j.velocity()) <= j.maxVel() * 1.0001f);
        }
    }
}

void test_motion_tracks_moving_target() {
    JointMotion j = makeJoint(3, 90);
    Checker c(j);
    float worst = 0;
    for (int k = 0; k < 2000; k++) {  // seno di 20 gradi a 0.2 Hz: picco 25 gradi/s
        const float t = static_cast<float>(k) * DT;
        j.setTarget(90 + 20 * std::sin(2 * 3.14159265f * 0.2f * t));
        c.step(j, 0, 180);
        if (k > 100) worst = std::max(worst, std::fabs(j.position() - j.target()));
    }
    c.check("inseguimento");
    char msg[80];
    snprintf(msg, sizeof(msg), "inseguimento seno 20 deg 0.2 Hz: errore massimo %.2f deg", static_cast<double>(worst));
    report(msg);
    TEST_ASSERT_TRUE(worst < 3);  // ritardo atteso ~ v^2/(2a) = 1.6 gradi
}

void test_synchronize() {
    float worstLine = 0, worstSpread = 0;
    for (int run = 0; run < 300; run++) {
        float from[NUM_JOINTS], to[NUM_JOINTS];
        JointMotion j[NUM_JOINTS];
        randomPose(from);
        randomPose(to);
        const float speed = run % 3 == 0 ? 1.0f : uniform(0.05f, 1);
        float slowest = 0;
        for (int i = 0; i < NUM_JOINTS; i++) {
            j[i] = makeJoint(i, from[i]);
            slowest = std::max(slowest, JointMotion::duration(to[i] - from[i], j[i].maxVel(), j[i].maxAcc()));
        }
        synchronize(j, NUM_JOINTS, to, speed);
        int first = 0, last = 0;
        for (int k = 1; k < 20000 && last == 0; k++) {
            int done = 0;
            float sMin = 1, sMax = 0;
            for (int i = 0; i < NUM_JOINTS; i++) {
                j[i].step(DT);
                done += j[i].settled();
                // Sotto 1 grado l'aggancio finale (2e-4 gradi) pesa troppo per misurare frazioni di percorso e di tempo
                if (std::fabs(to[i] - from[i]) < 1) continue;
                if (j[i].settled() && first == 0) first = k;
                const float s = (j[i].position() - from[i]) / (to[i] - from[i]);
                sMin = std::min(sMin, s);
                sMax = std::max(sMax, s);
            }
            worstLine = std::max(worstLine, sMax - sMin);
            if (done == NUM_JOINTS) last = k;
        }
        TEST_ASSERT_TRUE(last > 0);
        const float total = static_cast<float>(last) * DT;
        worstSpread = std::max(worstSpread, static_cast<float>(last - first) * DT / total);
        TEST_ASSERT_TRUE(total >= slowest / speed - 3 * DT);
        TEST_ASSERT_TRUE(total <= slowest / speed * 1.1f + 5 * DT);
    }
    char msg[120];
    snprintf(msg, sizeof(msg), "sincronia: scarto dalla retta %.4f, scarto di arrivo %.1f%% della durata",
             static_cast<double>(worstLine), static_cast<double>(100 * worstSpread));
    report(msg);
    TEST_ASSERT_TRUE(worstLine < 0.01f);
    TEST_ASSERT_TRUE(worstSpread < 0.05f);
}

void test_synchronize_while_moving() {
    for (int run = 0; run < 100; run++) {
        JointMotion j[NUM_JOINTS];
        float pose[NUM_JOINTS];
        randomPose(pose);
        for (int i = 0; i < NUM_JOINTS; i++) j[i] = makeJoint(i, pose[i]);
        Checker c[NUM_JOINTS] = {Checker(j[0]), Checker(j[1]), Checker(j[2]), Checker(j[3]), Checker(j[4])};
        for (int k = 0; k < 1500; k++) {
            if (k % (1 + run) == 0) {
                randomPose(pose);
                if (k % 3 == 0) pose[k % NUM_JOINTS] = j[k % NUM_JOINTS].position();  // "fermati qui" in corsa
                synchronize(j, NUM_JOINTS, pose, uniform(0.1f, 1));
            }
            for (int i = 0; i < NUM_JOINTS; i++) c[i].step(j[i], 0, 180);
        }
        for (int i = 0; i < NUM_JOINTS; i++) c[i].check("sincronia in corsa");
        synchronize(j, NUM_JOINTS, REST, 1);
        for (int k = 0; k < 1500; k++)  // 30 s: nessun giunto deve restare indietro con scale minuscole
            for (int i = 0; i < NUM_JOINTS; i++) j[i].step(DT);
        for (int i = 0; i < NUM_JOINTS; i++) TEST_ASSERT_EQUAL_FLOAT(REST[i], j[i].position());
    }
}

void test_synchronize_ignores_bad_input() {
    JointMotion j[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) j[i] = makeJoint(i, 50);
    float to[NUM_JOINTS] = {60, NAN, 70, INFINITY, 80};
    synchronize(j, NUM_JOINTS, to, NAN);
    TEST_ASSERT_EQUAL_FLOAT(50, j[0].target());
    synchronize(j, NUM_JOINTS, to, 1);
    for (int k = 0; k < 500; k++)
        for (JointMotion& m : j) m.step(DT);
    const float expected[NUM_JOINTS] = {60, 50, 70, 50, 80};
    for (int i = 0; i < NUM_JOINTS; i++) TEST_ASSERT_EQUAL_FLOAT(expected[i], j[i].position());
}

void test_duration() {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, JointMotion::duration(90, 60, 120));    // trapezio: 90/60 + 60/120
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, JointMotion::duration(-7.5f, 60, 120)); // triangolo: 2*sqrt(7.5/120)
    TEST_ASSERT_EQUAL_FLOAT(0, JointMotion::duration(0, 60, 120));
}

// ---------------------------------------------------------------- cinematica

struct FkCase { float deg[NUM_JOINTS]; Vec3 joint[NUM_JOINTS]; };
// Generati con OLD/alto-livello/kinematics.py (numpy, doppia precisione)
const FkCase FK[] = {
    {{90, 180, 10, 90, 90}, {{-17.2000f, 0.0000f, 56.5000f}, {102.6668f, -0.0000f, 62.1528f}, {107.7494f, -0.0000f, 101.8286f}, {-55.9132f, 0.0000f, 122.7942f}, {-93.9127f, 0.0000f, 122.9932f}}},
    {{0, 0, 0, 0, 0}, {{-0.0000f, 17.2000f, 56.5000f}, {-0.0000f, 124.1208f, 2.0211f}, {-0.0000f, 105.9612f, -33.6191f}, {0.0000f, -41.0549f, 41.2893f}, {-37.7168f, -45.1812f, 43.3918f}}},
    {{180, 180, 180, 180, 180}, {{-0.0000f, -17.2000f, 56.5000f}, {0.0000f, 102.6668f, 62.1528f}, {0.0000f, 104.5510f, 22.1972f}, {0.0000f, 269.3679f, 29.9697f}, {37.7168f, 264.7420f, 29.7516f}}},
    {{90, 90, 90, 90, 90}, {{-17.2000f, 0.0000f, 56.5000f}, {-47.9547f, -0.0000f, 172.4920f}, {-58.2063f, -0.0000f, 211.1560f}, {-217.6953f, 0.0000f, 168.8683f}, {-252.9654f, 0.0000f, 154.7255f}}},
    {{45, 120, 60, 30, 150}, {{-12.1622f, 12.1622f, 56.5000f}, {15.7430f, -15.7430f, 169.8252f}, {10.4431f, -10.4431f, 209.1167f}, {-104.1629f, 104.1629f, 178.1987f}, {-90.7383f, 133.5789f, 158.2367f}}},
    {{137.5f, 22.25f, 101.75f, 163, 12.5f}, {{-11.6202f, -12.6812f, 56.5000f}, {-92.6533f, -101.1134f, 52.8432f}, {-119.2661f, -130.1561f, 59.7917f}, {-138.6302f, -151.2884f, -102.6997f}, {-172.3423f, -137.3745f, -113.3722f}}},
    {{10, 170, 5, 175, 80}, {{-2.9867f, 16.9387f, 56.5000f}, {17.2277f, -97.7029f, 85.6322f}, {16.1351f, -91.5066f, 125.1343f}, {-12.1602f, 68.9639f, 99.1804f}, {-16.7214f, 106.2409f, 93.3825f}}},
};

void test_forward_matches_python() {
    for (const FkCase& c : FK) {
        Pose p;
        forward(c.deg, p);
        for (int i = 0; i < NUM_JOINTS; i++) TEST_ASSERT_TRUE(length(minus(p.joint[i + 1], c.joint[i])) < 1e-3f);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1, length(p.ex));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0, dotp(p.ex, p.ez));
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, p.ey.x, p.ez.y * p.ex.z - p.ez.z * p.ex.y);  // terna destra
    }
}

void test_geometric_jacobian_matches_differences() {
    // Il Jacobiano interno si costruisce da axis/joint e dalla scala: qui si verificano proprio quei dati
    const float h = 0.5f;
    float worstPos = 0, worstDir = 0;
    for (int t = 0; t < 500; t++) {
        float q[NUM_JOINTS];
        randomPose(q);
        Pose p;
        forward(q, p);
        for (int i = 0; i < NUM_JOINTS; i++) {
            float a[NUM_JOINTS], b[NUM_JOINTS];
            std::copy(q, q + NUM_JOINTS, a);
            std::copy(q, q + NUM_JOINTS, b);
            a[i] -= h;
            b[i] += h;
            Pose pa, pb;
            forward(a, pa);
            forward(b, pb);
            const float k = JOINTS[i].scale * DEG;
            const Vec3 w = p.axis[i], r = minus(p.joint[NUM_JOINTS], p.joint[i]);
            const Vec3 lin = {k * (w.y * r.z - w.z * r.y), k * (w.z * r.x - w.x * r.z), k * (w.x * r.y - w.y * r.x)};
            const Vec3 dx = {k * (w.y * p.ex.z - w.z * p.ex.y), k * (w.z * p.ex.x - w.x * p.ex.z), k * (w.x * p.ex.y - w.y * p.ex.x)};
            const Vec3 np = minus(pb.joint[NUM_JOINTS], pa.joint[NUM_JOINTS]), nx = minus(pb.ex, pa.ex);
            worstPos = std::max(worstPos, length(minus(lin, {np.x / (2 * h), np.y / (2 * h), np.z / (2 * h)})));
            worstDir = std::max(worstDir, length(minus(dx, {nx.x / (2 * h), nx.y / (2 * h), nx.z / (2 * h)})));
        }
    }
    TEST_ASSERT_TRUE(worstPos < 1e-3f);  // mm/grado, su valori fino a ~7
    TEST_ASSERT_TRUE(worstDir < 1e-5f);
}

void test_mount_round_trip() {
    Mount m;  // base ruotata di 90 gradi attorno a x: z della base esce verso -y del mondo
    const float R[3][3] = {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}};
    std::copy(&R[0][0], &R[0][0] + 9, &m.R[0][0]);
    m.t = {10, 20, 30};
    const Vec3 w = m.toWorld({1, 2, 3});
    TEST_ASSERT_EQUAL_FLOAT(11, w.x);
    TEST_ASSERT_EQUAL_FLOAT(17, w.y);
    TEST_ASSERT_EQUAL_FLOAT(32, w.z);
    TEST_ASSERT_TRUE(length(minus(m.toBase(w), {1, 2, 3})) < 1e-5f);
    TEST_ASSERT_TRUE(length(minus(m.dirToBase({0, 0, 1}), {0, 1, 0})) < 1e-6f);
    TEST_ASSERT_TRUE(length(minus(m.dirToWorld({0, 1, 0}), {0, 0, 1})) < 1e-6f);
}

void test_inverse_convergence() {
    const Workspace bench = Workspace::bench(), empty;
    const int N = 2000;
    for (int mode = 0; mode < 3; mode++) {  // 0: banco da riposo, 1: banco da posa libera casuale, 2: senza ostacoli
        const Workspace& ws = mode == 2 ? empty : bench;
        int ok = 0, collision = 0, diverged = 0, iterMax = 0;
        long iterSum = 0;
        for (int t = 0; t < N; t++) {
            float q[NUM_JOINTS], seed[NUM_JOINTS];
            Pose p;
            // Punto raggiungibile per costruzione da una posa che non tocca nulla
            do {
                randomPose(q);
                forward(q, p);
            } while (ws.poseBlocked(p));
            std::copy(REST, REST + NUM_JOINTS, seed);
            if (mode == 1) do randomPose(seed); while (ws.poseBlocked(seed));
            const IkResult r = inverse(p.joint[NUM_JOINTS], seed, ws);
            iterSum += r.iterations;
            iterMax = std::max(iterMax, r.iterations);
            if (r.status == IkStatus::Ok) {
                ok++;
                Pose got;  // la promessa si ricontrolla da fuori
                forward(r.deg, got);
                TEST_ASSERT_TRUE(length(minus(got.joint[NUM_JOINTS], p.joint[NUM_JOINTS])) <= 2.001f);
                TEST_ASSERT_TRUE(insideLimits(r.deg));
                TEST_ASSERT_FALSE(ws.poseBlocked(r.deg));
            } else if (r.status == IkStatus::Collision) collision++;
            else diverged++;
        }
        const char* names[] = {"banco, seme riposo", "banco, seme casuale", "senza ostacoli"};
        char msg[160];
        snprintf(msg, sizeof(msg), "IK %s: ok %.1f%%, collisione %.1f%%, non converge %.1f%%, iterazioni medie %.1f max %d",
                 names[mode], 100.0 * ok / N, 100.0 * collision / N, 100.0 * diverged / N,
                 static_cast<double>(iterSum) / N, iterMax);
        report(msg);
        TEST_ASSERT_TRUE(ok >= 0.95 * N);
        TEST_ASSERT_TRUE(iterMax <= 256);  // tetto di 250 piu' l'ultima rifinitura
    }
}

void test_inverse_failures() {
    const Workspace ws = Workspace::bench();
    const float bad[NUM_JOINTS] = {90, NAN, 90, 90, 90};
    TEST_ASSERT_TRUE(inverse({NAN, 0, 0}, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(inverse({0, INFINITY, 0}, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(inverse({-100, 0, 150}, bad, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(insideLimits(inverse({-100, 0, 150}, bad, ws).deg));
    TEST_ASSERT_TRUE(inverse({-100, 0, 150}, REST, ws, NAN).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(inverse({-2000, 0, 100}, REST, ws).status == IkStatus::NoConvergence);
    TEST_ASSERT_TRUE(inverse({100, 0, -30}, REST, ws).status == IkStatus::Collision);   // dentro la scatola
    TEST_ASSERT_TRUE(inverse({-100, 0, -90}, REST, ws).status == IkStatus::Collision);  // sotto il pavimento
}

// Misura indipendente dal codice interno
void measureView(const float* deg, const Vec3& point, const Vec3& up, float upSign, float& aim, float& roll) {
    Pose p;
    forward(deg, p);
    const Vec3 d = minus(point, p.joint[NUM_JOINTS]);
    aim = std::acos(std::min(1.0f, dotp(d, p.ex) / length(d))) / DEG;
    // "alto" del mondo proiettato sul piano immagine, confrontato con l'alto della camera
    const float along = dotp(up, p.ex);
    const Vec3 proj = {up.x - along * p.ex.x, up.y - along * p.ex.y, up.z - along * p.ex.z};
    roll = std::acos(std::max(-1.0f, std::min(1.0f, upSign * dotp(proj, p.ez) / length(proj)))) / DEG;
}

void test_look_at_random_points() {
    // mode 0: base in piano, banco. 1: base a muro (l'alto del mondo e' -x della base), nessun ostacolo. 2: camera capovolta
    for (int mode = 0; mode < 3; mode++) {
        const Workspace ws = mode == 0 ? Workspace::bench() : Workspace();
        const Vec3 up = mode == 0 ? Vec3{0, 0, 1} : Vec3{-1, 0, 0};
        CameraConfig cam;
        cam.upSign = mode == 2 ? -1.0f : 1.0f;
        const int N = 1000;
        int ok = 0, collision = 0, level = 0, iterMax = 0;
        long iterSum = 0;
        float aimMax = 0;
        for (int t = 0; t < N; t++) {
            // Semispazio davanti alla base (z > 0 della base), da 0.4 a 3 m
            Vec3 dir;
            do dir = {uniform(-1, 1), uniform(-1, 1), uniform(0, 1)};
            while (length(dir) > 1 || length(dir) < 0.1f);
            const float k = uniform(400, 3000) / length(dir);
            const Vec3 point = {dir.x * k, dir.y * k, dir.z * k};
            const IkResult r = lookAt(point, up, REST, REST, ws, cam);
            iterSum += r.iterations;
            iterMax = std::max(iterMax, r.iterations);
            if (r.status == IkStatus::Collision) collision++;
            if (r.status != IkStatus::Ok) continue;
            ok++;
            float aim, roll;
            measureView(r.deg, point, up, cam.upSign, aim, roll);
            aimMax = std::max(aimMax, aim);
            level += roll < 5;
            TEST_ASSERT_TRUE(aim <= 1.05f);  // acos in float vale ~0.03 gradi vicino a 1
            TEST_ASSERT_FLOAT_WITHIN(0.1f, r.aimErrDeg, aim);
            TEST_ASSERT_FLOAT_WITHIN(0.2f, r.rollErrDeg, roll);
            TEST_ASSERT_TRUE(insideLimits(r.deg));
            TEST_ASSERT_FALSE(ws.poseBlocked(r.deg));
        }
        const char* names[] = {"piano+banco", "muro", "muro, camera capovolta"};
        char msg[200];
        snprintf(msg, sizeof(msg), "lookAt %s: ok %.1f%%, collisione %.1f%%, orizzonte <5 deg %.1f%%, errore max %.2f deg, iterazioni medie %.1f max %d",
                 names[mode], 100.0 * ok / N, 100.0 * collision / N, 100.0 * level / N, static_cast<double>(aimMax),
                 static_cast<double>(iterSum) / N, iterMax);
        report(msg);
        TEST_ASSERT_TRUE(ok >= 0.95 * N);
        TEST_ASSERT_TRUE(iterMax <= 256);  // tetto di 250 piu' l'ultima rifinitura
    }
}

void test_look_at_is_continuous() {
    // Punto che si sposta di ~1 grado per volta: la posa non deve saltare fra configurazioni diverse
    const Workspace ws;
    float q[NUM_JOINTS];
    std::copy(REST, REST + NUM_JOINTS, q);
    float worst = 0;
    for (int k = 0; k <= 120; k++) {
        const float a = static_cast<float>(k - 60) * DEG;
        const Vec3 point = {300 * std::sin(a * 0.5f), 1000 * std::sin(a), 1000 * std::cos(a)};
        const IkResult r = lookAt(point, {-1, 0, 0}, q, REST, ws);
        TEST_ASSERT_TRUE(r.status == IkStatus::Ok);
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (k > 0) worst = std::max(worst, std::fabs(r.deg[i] - q[i]));
            q[i] = r.deg[i];
        }
    }
    char msg[80];
    snprintf(msg, sizeof(msg), "lookAt continuo: salto massimo per giunto %.2f deg", static_cast<double>(worst));
    report(msg);
    TEST_ASSERT_TRUE(worst < 10);
}

void test_look_at_failures() {
    const Workspace ws;
    const Vec3 up = {0, 0, 1};
    const float bad[NUM_JOINTS] = {90, 90, INFINITY, 90, 90};
    Pose p;
    forward(REST, p);
    TEST_ASSERT_TRUE(lookAt(p.joint[NUM_JOINTS], up, REST, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(lookAt({NAN, 0, 0}, up, REST, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(lookAt({0, 0, 1000}, {0, 0, 0}, REST, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(lookAt({0, 0, 1000}, up, bad, REST, ws).status == IkStatus::InvalidInput);
    TEST_ASSERT_TRUE(lookAt({0, 0, 1000}, up, REST, bad, ws).status == IkStatus::InvalidInput);
    // Punto quasi sulla camera: qualunque esito va bene, purche' i numeri restino validi
    for (float d : {1.1f, 3.0f, 10.0f, 50.0f}) {
        const Vec3 e = p.joint[NUM_JOINTS];
        TEST_ASSERT_TRUE(insideLimits(lookAt({e.x, e.y + d, e.z}, up, REST, REST, ws).deg));
    }
}

// ---------------------------------------------------------------- volumi

// Posa finta con un solo link significativo; gli altri giunti stanno raccolti nel suo primo estremo
Pose linkPose(const Vec3& a, const Vec3& b) {
    Pose p;
    for (int i = 0; i < NUM_JOINTS; i++) p.joint[i] = a;
    p.joint[NUM_JOINTS] = b;
    return p;
}

void test_workspace_link_crosses_box() {
    Workspace ws;
    TEST_ASSERT_TRUE(ws.addBox({{-10, -10, -10}, {10, 10, 10}}));
    // Estremi fuori, link che attraversa: il vecchio controllo sui soli giunti non lo vedeva
    TEST_ASSERT_TRUE(ws.poseBlocked(linkPose({-50, 0, 0}, {50, 0, 0})));
    TEST_ASSERT_FALSE(ws.poseBlocked(linkPose({-50, 11, 0}, {50, 11, 0})));
    // Diagonale x+y=22: distanza dallo spigolo (10,10) = 2/sqrt(2) = 1.4142
    const Pose diag = linkPose({0, 22, 0}, {22, 0, 0});
    ws.setLinkRadius(1.40f);
    TEST_ASSERT_FALSE(ws.poseBlocked(diag));
    ws.setLinkRadius(1.43f);
    TEST_ASSERT_TRUE(ws.poseBlocked(diag));
    // Vertice (10,10,10) e punto piu' vicino a meta' link in (12,12,12): sqrt(12) = 3.4641
    const Pose corner = linkPose({22, 2, 12}, {2, 22, 12});
    ws.setLinkRadius(3.45f);
    TEST_ASSERT_FALSE(ws.poseBlocked(corner));
    ws.setLinkRadius(3.48f);
    TEST_ASSERT_TRUE(ws.poseBlocked(corner));
    // Link interamente dentro e link di lunghezza nulla
    ws.setLinkRadius(0);
    TEST_ASSERT_TRUE(ws.poseBlocked(linkPose({-1, 0, 0}, {1, 0, 0})));
    TEST_ASSERT_FALSE(ws.poseBlocked(linkPose({20, 0, 0}, {20, 0, 0})));
}

void test_workspace_floor_and_points() {
    Workspace ws;
    ws.setFloor(0);
    TEST_ASSERT_FALSE(ws.poseBlocked(linkPose({0, 0, 50}, {10, 0, 5})));
    ws.setLinkRadius(6);
    TEST_ASSERT_TRUE(ws.poseBlocked(linkPose({0, 0, 50}, {10, 0, 5})));
    // La base (giunto 0) e' fissa e non conta, nemmeno sotto il pavimento
    Pose base = linkPose({0, 0, 50}, {10, 0, 50});
    base.joint[0] = {0, 0, -100};
    TEST_ASSERT_FALSE(ws.poseBlocked(base));

    Workspace box;
    box.addBox({{10, 10, 10}, {0, 0, 0}});  // angoli scambiati
    TEST_ASSERT_TRUE(box.pointBlocked({5, 5, 5}));
    TEST_ASSERT_FALSE(box.pointBlocked({13, 14, 5}));
    TEST_ASSERT_FALSE(box.pointBlocked({13, 14, 5}, 4.9f));  // distanza 3-4-5
    TEST_ASSERT_TRUE(box.pointBlocked({13, 14, 5}, 5.1f));
    TEST_ASSERT_TRUE(box.pointBlocked({NAN, 0, 0}));
    TEST_ASSERT_FALSE(box.addBox({{NAN, 0, 0}, {1, 1, 1}}));
    for (int i = 1; i < Workspace::MAX_BOXES; i++) TEST_ASSERT_TRUE(box.addBox({{0, 0, 0}, {1, 1, 1}}));
    TEST_ASSERT_FALSE(box.addBox({{0, 0, 0}, {1, 1, 1}}));
}

void test_workspace_matches_sampling() {
    // Oracolo a forza bruta: punti fitti lungo il link. Il raggio a cui scatta il contatto deve coincidere.
    for (int t = 0; t < 2000; t++) {
        const Vec3 a = {uniform(-50, 50), uniform(-50, 50), uniform(-50, 50)};
        const Vec3 b = {uniform(-50, 50), uniform(-50, 50), uniform(-50, 50)};
        const Box box = {{-15, -10, -5}, {15, 10, 5}};
        float nearest = INFINITY;
        for (int k = 0; k <= 2000; k++) {
            const float s = static_cast<float>(k) / 2000;
            const float x = std::max(0.0f, std::fabs(a.x + s * (b.x - a.x)) - 15);
            const float y = std::max(0.0f, std::fabs(a.y + s * (b.y - a.y)) - 10);
            const float z = std::max(0.0f, std::fabs(a.z + s * (b.z - a.z)) - 5);
            nearest = std::min(nearest, std::sqrt(x * x + y * y + z * z));
        }
        Workspace ws;
        ws.addBox(box);
        ws.setLinkRadius(nearest + 0.01f);
        TEST_ASSERT_TRUE(ws.poseBlocked(linkPose(a, b)));
        if (nearest > 0.1f) {
            ws.setLinkRadius(nearest - 0.05f);
            TEST_ASSERT_FALSE(ws.poseBlocked(linkPose(a, b)));
        }
    }
}

void test_rest_pose_is_free_on_bench() {
    Workspace ws = Workspace::bench();
    TEST_ASSERT_FALSE(ws.poseBlocked(REST));
    // Punto piu' vicino alla scatola (z max 0): la spalla, z = 56.5, ma a x=-17.2; sul bordo x=40 il link e' a
    // z = 56.5 + 57.2/119.8668*5.6528 = 59.1975. La distanza minima e' quasi quella: contatto fra 59 e 59.25 mm.
    ws.setLinkRadius(59.0f);
    TEST_ASSERT_FALSE(ws.poseBlocked(REST));
    ws.setLinkRadius(59.25f);
    TEST_ASSERT_TRUE(ws.poseBlocked(REST));
}

void test_path() {
    const float a[NUM_JOINTS] = {0, 90, 90, 90, 90}, b[NUM_JOINTS] = {180, 90, 90, 90, 90};
    Pose pa, pb, mid;
    forward(a, pa);
    forward(b, pb);
    forward(FK[3].deg, mid);  // {90,90,90,90,90}: a meta' strada
    const Vec3 e = mid.joint[NUM_JOINTS];
    Workspace ws;
    ws.addBox({{e.x - 20, e.y - 20, e.z - 20}, {e.x + 20, e.y + 20, e.z + 20}});
    TEST_ASSERT_FALSE(ws.poseBlocked(a));
    TEST_ASSERT_FALSE(ws.poseBlocked(b));
    TEST_ASSERT_TRUE(ws.pathBlocked(a, b));                 // ostacolo in mezzo
    TEST_ASSERT_FALSE(ws.pathBlocked(FK[3].deg, b));        // parte bloccato ma ne esce
    TEST_ASSERT_TRUE(ws.pathBlocked(a, FK[3].deg));         // arriva bloccato
    TEST_ASSERT_TRUE(ws.pathBlocked(FK[3].deg, FK[3].deg)); // resta bloccato
    TEST_ASSERT_FALSE(ws.pathBlocked(a, a));
    const float bad[NUM_JOINTS] = {NAN, 90, 90, 90, 90};
    TEST_ASSERT_TRUE(ws.pathBlocked(a, bad));
    // Uscire da un ostacolo per attraversarne un altro non va bene
    Workspace two = ws;
    two.addBox({{pa.joint[5].x - 5, pa.joint[5].y - 5, pa.joint[5].z - 5}, {pa.joint[5].x + 5, pa.joint[5].y + 5, pa.joint[5].z + 5}});
    TEST_ASSERT_TRUE(two.pathBlocked(a, b));
}

// ---------------------------------------------------------------- regressioni dalla revisione

Box boxAround(const Vec3& c, float hx, float hy, float hz) {
    return {{c.x - hx, c.y - hy, c.z - hz}, {c.x + hx, c.y + hy, c.z + hz}};
}
void mix(const float* a, const float* b, float t, float* out) {
    for (int i = 0; i < NUM_JOINTS; i++) out[i] = a[i] + t * (b[i] - a[i]);
}

void test_path_samples_bound() {
    const float a[NUM_JOINTS] = {0, 90, 90, 90, 90}, b[NUM_JOINTS] = {180, 90, 90, 90, 90};
    // Base: raggio 17.2+120+40+165+38 = 380.2 mm, mezzo giro = 1194.4 mm
    TEST_ASSERT_EQUAL_INT(120, pathSamples(a, b));
    TEST_ASSERT_EQUAL_INT(12, pathSamples(a, b, 100));
    TEST_ASSERT_EQUAL_INT(1, pathSamples(a, a));
    for (int t = 0; t < 300; t++) {
        float from[NUM_JOINTS], to[NUM_JOINTS], q[NUM_JOINTS];
        randomPose(from);
        randomPose(to);
        const int n = pathSamples(from, to);
        Pose prev, cur;
        forward(from, prev);
        for (int k = 1; k <= n; k++) {
            mix(from, to, static_cast<float>(k) / static_cast<float>(n), q);
            forward(q, cur);
            for (int j = 1; j <= NUM_JOINTS; j++)
                TEST_ASSERT_TRUE(length(minus(cur.joint[j], prev.joint[j])) <= 10.01f);
            prev = cur;
        }
    }
}

void test_path_sees_thin_obstacles() {
    // La punta passa per costruzione dentro l'ostacolo: il percorso va sempre rifiutato
    int panels = 0, bars = 0;
    for (int t = 0; t < 3000; t++) {
        float a[NUM_JOINTS], b[NUM_JOINTS], q[NUM_JOINTS];
        randomPose(a);
        randomPose(b);
        mix(a, b, uniform(0.1f, 0.9f), q);
        Pose p;
        forward(q, p);
        const Vec3 tip = p.joint[NUM_JOINTS];
        Workspace panel, bar;
        panel.addBox(boxAround(tip, 40, 0.5f, 40));  // 1 mm
        // Barra 20x20 lungo uno dei tre assi, toccata solo dagli ultimi millimetri della punta
        const Vec3 c = {tip.x + 9 * p.ex.x, tip.y + 9 * p.ex.y, tip.z + 9 * p.ex.z};
        bar.addBox(boxAround(c, t % 3 == 0 ? 60.0f : 10.0f, t % 3 == 1 ? 60.0f : 10.0f, t % 3 == 2 ? 60.0f : 10.0f));
        if (!panel.poseBlocked(a) && !panel.poseBlocked(b)) {
            panels++;
            TEST_ASSERT_TRUE(panel.pathBlocked(a, b));
        }
        if (!bar.poseBlocked(a) && !bar.poseBlocked(b)) {
            bars++;
            TEST_ASSERT_TRUE(bar.pathBlocked(a, b));
        }
    }
    TEST_ASSERT_TRUE(panels > 1000 && bars > 1000);
}

void test_path_has_no_false_alarms() {
    // Se il braccio resta sempre a piu' di 5 mm (mezzo passo) il percorso deve passare
    int freePaths = 0;
    for (int t = 0; t < 600; t++) {
        float a[NUM_JOINTS], b[NUM_JOINTS], q[NUM_JOINTS];
        randomPose(a);
        randomPose(b);
        Workspace ws = Workspace::bench();
        ws.addBox(boxAround({uniform(-300, 300), uniform(-300, 300), uniform(0, 400)}, 40, 40, 40));
        ws.setLinkRadius(10);
        float nearest = INFINITY;
        const int n = pathSamples(a, b, 1);
        for (int k = 0; k <= n; k++) {
            mix(a, b, static_cast<float>(k) / static_cast<float>(n), q);
            nearest = std::min(nearest, ws.clearance(q));
        }
        if (nearest > 5.1f) {
            freePaths++;
            TEST_ASSERT_FALSE(ws.pathBlocked(a, b));
        } else if (nearest < 0) {
            TEST_ASSERT_TRUE(ws.poseBlocked(a) || ws.pathBlocked(a, b));
        }
    }
    TEST_ASSERT_TRUE(freePaths > 50);
}

void test_path_near_contact_at_ends() {
    // Posa a 2 mm dalla scatola: allontanarsi e tornare deve restare possibile (niente raggio gonfiato fisso)
    Workspace ws = Workspace::bench();
    ws.setLinkRadius(ws.clearance(REST) - 2);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2, ws.clearance(REST));
    const float up[NUM_JOINTS] = {90, 120, 10, 90, 90};
    TEST_ASSERT_FALSE(ws.poseBlocked(REST));
    TEST_ASSERT_FALSE(ws.pathBlocked(REST, up));
    TEST_ASSERT_FALSE(ws.pathBlocked(up, REST));
}

void test_clearance_values() {
    // Base a 90 gradi: tutto il braccio sta nel piano y = 0, la punta a (-253, 0, 154.7)
    const float* q = FK[3].deg;
    for (float depth : {1.0f, 3.0f, 10.0f, 15.0f}) {
        Workspace ws;
        ws.addBox({{-300, depth - 30, 0}, {-100, depth, 400}});
        TEST_ASSERT_FLOAT_WITHIN(0.01f, -depth, ws.clearance(q));
        ws.setLinkRadius(4);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, -depth - 4, ws.clearance(q));
    }
    Workspace away;
    away.addBox({{-300, 12, 0}, {-100, 30, 400}});
    away.setLinkRadius(4);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8, away.clearance(q));
    Workspace floor;
    floor.setFloor(66.5f);  // la spalla e' a 56.5
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -10, floor.clearance(REST));
    const float bad[NUM_JOINTS] = {NAN, 0, 0, 0, 0};
    TEST_ASSERT_TRUE(floor.clearance(bad) < -1e6f);
}

void test_clearance_changes_no_faster_than_the_box_moves() {
    // Vale per una vera distanza con segno, dentro e fuori: spostando il box di d la clearance cambia al piu' di d.
    // Garantisce anche che la profondita' non superi mai lo spostamento che basta a liberare il braccio.
    int inside = 0;
    for (int t = 0; t < 20000; t++) {
        float q[NUM_JOINTS];
        randomPose(q);
        const Vec3 c = {uniform(-250, 250), uniform(-250, 250), uniform(0, 300)};
        const float hx = uniform(1, 80), hy = uniform(1, 80), hz = uniform(1, 80);
        const Vec3 d = {uniform(-20, 20), uniform(-20, 20), uniform(-20, 20)};
        Workspace one, two;
        one.addBox(boxAround(c, hx, hy, hz));
        two.addBox(boxAround({c.x + d.x, c.y + d.y, c.z + d.z}, hx, hy, hz));
        const float c1 = one.clearance(q), c2 = two.clearance(q);
        inside += c1 < 0;
        TEST_ASSERT_TRUE(std::fabs(c1 - c2) <= length(d) + 0.01f);
        TEST_ASSERT_TRUE(one.poseBlocked(q) == (c1 <= 1e-3f));
    }
    TEST_ASSERT_TRUE(inside > 200);
}

void test_escape_does_not_cross_the_obstacle() {
    // Punta a y = 0, 3 mm dentro una barra 30x30 la cui faccia vicina e' a y = +3.
    // Base verso 0 gradi = y crescente (esce subito), verso 180 = attraversa la barra.
    const float* start = FK[3].deg;
    const float out[NUM_JOINTS] = {0, 90, 90, 90, 90}, across[NUM_JOINTS] = {180, 90, 90, 90, 90};
    Workspace ws;
    ws.addBox({{-250, -27, 0}, {-220, 3, 400}});
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -3, ws.clearance(start));
    TEST_ASSERT_FALSE(ws.poseBlocked(across));
    TEST_ASSERT_FALSE(ws.pathBlocked(start, out));
    TEST_ASSERT_TRUE(ws.pathBlocked(start, across));

    Workspace panel = ws;  // fuori dalla barra, ma con un pannello da 1 mm sulla strada
    panel.addBox({{-250, 60, 0}, {-100, 61, 400}});
    TEST_ASSERT_TRUE(panel.pathBlocked(start, out));

    Workspace two;  // dentro due ostacoli: uscire da uno andando a fondo nell'altro non vale
    two.addBox({{-250, -27, 0}, {-220, 3, 400}});
    two.addBox({{-250, -5, 0}, {-220, 25, 400}});
    TEST_ASSERT_TRUE(two.pathBlocked(start, out));
    TEST_ASSERT_TRUE(two.pathBlocked(start, across));
}

void test_hold_together_stays_on_the_line() {
    float worstLine = 0;
    for (int run = 0; run < 400; run++) {
        float from[NUM_JOINTS], to[NUM_JOINTS];
        JointMotion j[NUM_JOINTS];
        randomPose(from);
        randomPose(to);
        for (int i = 0; i < NUM_JOINTS; i++) j[i] = makeJoint(i, from[i]);
        synchronize(j, NUM_JOINTS, to, uniform(0.3f, 1));
        Checker c[NUM_JOINTS] = {Checker(j[0]), Checker(j[1]), Checker(j[2]), Checker(j[3]), Checker(j[4])};
        const int cut = 5 + run % 100;
        for (int k = 0; k < cut; k++)
            for (int i = 0; i < NUM_JOINTS; i++) c[i].step(j[i], 0, 180);
        float T = 0;
        for (const JointMotion& m : j) T = std::max(T, std::fabs(m.velocity()) / m.maxAcc());
        holdTogether(j, NUM_JOINTS);
        for (int k = 0; k < static_cast<int>(T / DT) + 3; k++) {
            for (int i = 0; i < NUM_JOINTS; i++) c[i].step(j[i], 0, 180);
            float sMin = 1, sMax = 0;
            for (int i = 0; i < NUM_JOINTS; i++) {
                if (std::fabs(to[i] - from[i]) < 1) continue;
                const float s = (j[i].position() - from[i]) / (to[i] - from[i]);
                sMin = std::min(sMin, s);
                sMax = std::max(sMax, s);
            }
            worstLine = std::max(worstLine, sMax - sMin);
        }
        for (int i = 0; i < NUM_JOINTS; i++) {
            c[i].check("holdTogether");
            TEST_ASSERT_TRUE(j[i].settled());  // fermi tutti entro il tempo comune
        }
    }
    char msg[80];
    snprintf(msg, sizeof(msg), "holdTogether: scarto dalla retta %.4f", static_cast<double>(worstLine));
    report(msg);
    TEST_ASSERT_TRUE(worstLine < 0.002f);
}

void test_hold_together_respects_limits() {
    // Giunti non sincronizzati, spesso lanciati verso il fine corsa: la frenata comune da sola sarebbe troppo lunga
    for (int run = 0; run < 2000; run++) {
        JointMotion j[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) {
            j[i] = makeJoint(i, uniform(0, 180));
            j[i].setTarget(uniform(0, 1) < 0.5f ? 0.0f : 180.0f);
        }
        Checker c[NUM_JOINTS] = {Checker(j[0]), Checker(j[1]), Checker(j[2]), Checker(j[3]), Checker(j[4])};
        const int cut = run % 150;
        for (int k = 0; k < cut + 60; k++) {
            if (k == cut) holdTogether(j, NUM_JOINTS);
            for (int i = 0; i < NUM_JOINTS; i++) c[i].step(j[i], 0, 180);
        }
        for (int i = 0; i < NUM_JOINTS; i++) {
            c[i].check("holdTogether ai limiti");
            TEST_ASSERT_TRUE(j[i].settled());
        }
    }
}

}  // namespace

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_motion_reaches_target_without_overshoot);
    RUN_TEST(test_motion_limits_with_random_commands);
    RUN_TEST(test_motion_scale_drop_near_limit);
    RUN_TEST(test_motion_reversal);
    RUN_TEST(test_motion_hold);
    RUN_TEST(test_motion_rejects_non_finite);
    RUN_TEST(test_motion_irregular_dt_stays_inside);
    RUN_TEST(test_motion_tracks_moving_target);
    RUN_TEST(test_synchronize);
    RUN_TEST(test_synchronize_while_moving);
    RUN_TEST(test_synchronize_ignores_bad_input);
    RUN_TEST(test_duration);
    RUN_TEST(test_forward_matches_python);
    RUN_TEST(test_geometric_jacobian_matches_differences);
    RUN_TEST(test_mount_round_trip);
    RUN_TEST(test_inverse_convergence);
    RUN_TEST(test_inverse_failures);
    RUN_TEST(test_look_at_random_points);
    RUN_TEST(test_look_at_is_continuous);
    RUN_TEST(test_look_at_failures);
    RUN_TEST(test_workspace_link_crosses_box);
    RUN_TEST(test_workspace_floor_and_points);
    RUN_TEST(test_workspace_matches_sampling);
    RUN_TEST(test_rest_pose_is_free_on_bench);
    RUN_TEST(test_path);
    RUN_TEST(test_path_samples_bound);
    RUN_TEST(test_path_sees_thin_obstacles);
    RUN_TEST(test_path_has_no_false_alarms);
    RUN_TEST(test_path_near_contact_at_ends);
    RUN_TEST(test_clearance_values);
    RUN_TEST(test_clearance_changes_no_faster_than_the_box_moves);
    RUN_TEST(test_escape_does_not_cross_the_obstacle);
    RUN_TEST(test_hold_together_stays_on_the_line);
    RUN_TEST(test_hold_together_respects_limits);
    return UNITY_END();
}
