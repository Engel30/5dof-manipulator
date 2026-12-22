#include "Kinematics.h"

#include <algorithm>
#include <cmath>

#include "Workspace.h"

namespace arm {

namespace {

// ---------- Vettori ----------
Vec3 add(const Vec3& a, const Vec3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 mul(const Vec3& a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
float norm(const Vec3& a) { return std::sqrt(dot(a, a)); }

constexpr float MAX_COORD = 1e6f;  // 1 km: oltre, i quadrati in float perdono senso
bool usable(const Vec3& v) {       // i confronti con NaN sono falsi, quindi copre anche NaN e inf
    return std::fabs(v.x) <= MAX_COORD && std::fabs(v.y) <= MAX_COORD && std::fabs(v.z) <= MAX_COORD;
}
bool usable(const float* deg) {
    for (int i = 0; i < NUM_JOINTS; i++)
        if (!std::isfinite(deg[i])) return false;
    return true;
}

// ---------- Minimi quadrati smorzati ----------
// Incognite: angoli servo in radianti. Si lavora sulle equazioni normali 5x5: (J^T J + lambda I) dq = -J^T r,
// equivalente alla forma J^T (J J^T + lambda I)^-1 ma con spazio per i termini di orizzonte e preferenza.
struct Lsq {
    float A[NUM_JOINTS][NUM_JOINTS] = {};
    float g[NUM_JOINTS] = {};
    float cost = 0;

    void addRow(const float* row, float residual, float weight) {
        const float w2 = weight * weight;
        for (int i = 0; i < NUM_JOINTS; i++) {
            for (int j = 0; j <= i; j++) A[i][j] += w2 * row[i] * row[j];  // basta il triangolo inferiore
            g[i] += w2 * row[i] * residual;
        }
        cost += w2 * residual * residual;
    }
    void addDiagonal(int i, float residual, float weight) {
        const float w2 = weight * weight;
        A[i][i] += w2;
        g[i] += w2 * residual;
        cost += w2 * residual * residual;
    }
};

// Cholesky sui soli giunti liberi. lambda > 0 rende la matrice definita positiva anche in singolarita'.
bool solveFree(const Lsq& q, float lambda, const bool* fixed, float* x) {
    float L[NUM_JOINTS][NUM_JOINTS];
    int idx[NUM_JOINTS], n = 0;
    for (int i = 0; i < NUM_JOINTS; i++) {
        x[i] = 0;
        if (!fixed[i]) idx[n++] = i;
    }
    float y[NUM_JOINTS];
    for (int i = 0; i < n; i++) {
        for (int j = 0; j <= i; j++) {
            float s = q.A[idx[i]][idx[j]] + (i == j ? lambda : 0.0f);
            for (int k = 0; k < j; k++) s -= L[i][k] * L[j][k];
            if (i == j) {
                if (!(s > 0)) return false;
                L[i][i] = std::sqrt(s);
            } else {
                L[i][j] = s / L[j][j];
            }
        }
        float s = -q.g[idx[i]];
        for (int k = 0; k < i; k++) s -= L[i][k] * y[k];
        y[i] = s / L[i][i];
    }
    for (int i = n - 1; i >= 0; i--) {
        float s = y[i];
        for (int k = i + 1; k < n; k++) s -= L[k][i] * x[idx[k]];
        x[idx[i]] = s / L[i][i];
    }
    return true;
}

// Passo che rispetta i limiti: un giunto a fine corsa che spinge fuori viene tolto e il resto si ricalcola,
// altrimenti gli altri giunti conterebbero su un contributo che non arriva.
bool solveStep(const Lsq& q, float lambda, const float* deg, float* dq) {
    bool fixed[NUM_JOINTS] = {};
    for (int pass = 0; pass <= NUM_JOINTS; pass++) {
        if (!solveFree(q, lambda, fixed, dq)) return false;
        bool changed = false;
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (fixed[i]) continue;
            if ((deg[i] <= JOINTS[i].minDeg && dq[i] < 0) || (deg[i] >= JOINTS[i].maxDeg && dq[i] > 0))
                fixed[i] = changed = true;
        }
        if (!changed) break;
    }
    return true;
}

constexpr float MAX_STEP_RAD = 0.5f;   // oltre, la linearizzazione non vale piu'
constexpr float MIN_STEP_RAD = 3e-4f;  // ~0.02 gradi: sotto la risoluzione dei servo
constexpr float MIN_GAIN = 1e-3f;      // miglioramento relativo sotto cui insistere e' tempo sprecato
constexpr int MAX_TOTAL_ITER = 250;    // tetto su tutti i semi: fissa il tempo di calcolo massimo sull'ESP32

// Levenberg-Marquardt: accetta solo passi che riducono il costo. eval(deg, Lsq&) riempie residui e Jacobiano.
// Si ferma sotto stopCost, quando il passo diventa trascurabile o dopo maxIter valutazioni.
template <class Eval>
int descend(float* deg, Eval eval, int maxIter, float stopCost) {
    Lsq cur;
    eval(deg, cur);
    float lambda = 1e-2f;
    int it = 0;
    while (it < maxIter && cur.cost > stopCost) {
        it++;
        float dq[NUM_JOINTS];
        if (!solveStep(cur, lambda, deg, dq)) {
            lambda *= 10.0f;
            continue;
        }
        float big = 0;
        for (float d : dq) big = std::max(big, std::fabs(d));
        const float shrink = big > MAX_STEP_RAD ? MAX_STEP_RAD / big : 1.0f;

        float trial[NUM_JOINTS], moved = 0;
        for (int i = 0; i < NUM_JOINTS; i++) {
            trial[i] = std::max(JOINTS[i].minDeg, std::min(JOINTS[i].maxDeg, deg[i] + dq[i] * shrink / DEG));
            moved = std::max(moved, std::fabs(trial[i] - deg[i]) * DEG);
        }
        if (moved < MIN_STEP_RAD) break;

        Lsq next;
        eval(trial, next);
        if (next.cost < cur.cost) {
            const bool stalled = next.cost > cur.cost * (1.0f - MIN_GAIN);
            std::copy(trial, trial + NUM_JOINTS, deg);
            cur = next;
            if (stalled) break;
            lambda = std::max(lambda * 0.2f, 1e-5f);
        } else {
            lambda *= 5.0f;
        }
    }
    return it;
}

// Colonna del Jacobiano geometrico: velocita' di p per rad/s del servo i. La scala DH entra qui.
Vec3 linearColumn(const Pose& pose, const Vec3& p, int i) {
    return mul(cross(pose.axis[i], sub(p, pose.joint[i])), JOINTS[i].scale);
}

// ---------- Semi di riserva ----------
// Coprono base a destra/sinistra e gomito aperto/chiuso; fissi, cosi' lo stesso comando da' sempre la stessa posa.
constexpr float SEEDS[][NUM_JOINTS] = {
    {90, 180, 10, 90, 90}, {45, 120, 60, 90, 90},  {135, 120, 60, 90, 90}, {90, 90, 90, 90, 90},
    {30, 160, 160, 90, 90}, {150, 160, 160, 90, 90}, {90, 165, 165, 90, 90},  // tutto disteso in avanti
    {30, 60, 120, 90, 45}, {150, 60, 120, 90, 45}, {90, 150, 40, 90, 135}, {90, 30, 60, 90, 90},
};
constexpr int NUM_SEEDS = sizeof(SEEDS) / sizeof(SEEDS[0]);

void clampToLimits(const float* in, float* out) {
    for (int i = 0; i < NUM_JOINTS; i++) out[i] = std::max(JOINTS[i].minDeg, std::min(JOINTS[i].maxDeg, in[i]));
}

IkResult invalidInput() {
    IkResult r;
    r.status = IkStatus::InvalidInput;
    for (int i = 0; i < NUM_JOINTS; i++) r.deg[i] = JOINTS[i].restDeg;  // mai angoli a caso, neanche in errore
    return r;
}

// ---------- Puntamento ----------
constexpr float W_ROLL = 0.15f, W_PREF = 0.01f;  // rispetto al puntamento (peso 1): priorita' separate di ~x15
constexpr float MIN_VIEW_MM = 1.0f;

struct View {
    Vec3 u;            // direzione camera -> punto
    float dist;
    float ry, rz, h;   // "alto" visto nell'immagine; h = 0 se si guarda in verticale (orizzonte indefinito)
    float aim, roll;   // rad
};

View look(const Pose& pose, const Vec3& point, const Vec3& up, float upSign) {
    View v;
    const Vec3 d = sub(point, pose.joint[NUM_JOINTS]);
    const float n = norm(d);
    v.dist = std::max(n, MIN_VIEW_MM);
    v.u = n > 0 ? mul(d, 1.0f / n) : pose.ex;
    v.aim = std::atan2(norm(cross(pose.ex, v.u)), dot(pose.ex, v.u));
    v.ry = dot(up, pose.ey);
    v.rz = upSign * dot(up, pose.ez);
    v.h = std::sqrt(v.ry * v.ry + v.rz * v.rz);
    v.roll = v.h > 1e-3f ? std::atan2(v.ry, v.rz) : 0.0f;
    return v;
}

}  // namespace

// ---------- Cinematica diretta ----------
void forward(const float* deg, Pose& out) {
    static constexpr float CA[NUM_JOINTS] = {__builtin_cosf(JOINTS[0].alpha), __builtin_cosf(JOINTS[1].alpha),
                                             __builtin_cosf(JOINTS[2].alpha), __builtin_cosf(JOINTS[3].alpha),
                                             __builtin_cosf(JOINTS[4].alpha)};
    static constexpr float SA[NUM_JOINTS] = {__builtin_sinf(JOINTS[0].alpha), __builtin_sinf(JOINTS[1].alpha),
                                             __builtin_sinf(JOINTS[2].alpha), __builtin_sinf(JOINTS[3].alpha),
                                             __builtin_sinf(JOINTS[4].alpha)};
    Vec3 p, x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    out.joint[0] = p;
    for (int i = 0; i < NUM_JOINTS; i++) {
        const JointConfig& c = JOINTS[i];
        const float theta = deg[i] * c.scale * DEG - c.theta0;
        const float ct = std::cos(theta), st = std::sin(theta);
        out.axis[i] = z;
        // Prodotto T * Ti della DH standard, scritto sugli assi: prima theta attorno a z, poi alpha attorno a x
        const Vec3 nx = add(mul(x, ct), mul(y, st));
        const Vec3 side = add(mul(x, -st), mul(y, ct));
        p = add(p, add(mul(z, c.d), mul(nx, c.a)));
        y = add(mul(side, CA[i]), mul(z, SA[i]));
        z = add(mul(side, -SA[i]), mul(z, CA[i]));
        x = nx;
        out.joint[i + 1] = p;
    }
    out.ex = x;
    out.ey = y;
    out.ez = z;
}

// ---------- Montaggio ----------
Vec3 Mount::dirToWorld(const Vec3& v) const {
    return {R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z, R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
            R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z};
}
Vec3 Mount::dirToBase(const Vec3& v) const {  // R e' ortonormale: l'inversa e' la trasposta
    return {R[0][0] * v.x + R[1][0] * v.y + R[2][0] * v.z, R[0][1] * v.x + R[1][1] * v.y + R[2][1] * v.z,
            R[0][2] * v.x + R[1][2] * v.y + R[2][2] * v.z};
}
Vec3 Mount::toWorld(const Vec3& p) const { return add(dirToWorld(p), t); }
Vec3 Mount::toBase(const Vec3& p) const { return dirToBase(sub(p, t)); }

const char* toString(IkStatus s) {
    switch (s) {
        case IkStatus::Ok: return "ok";
        case IkStatus::InvalidInput: return "invalid_input";
        case IkStatus::Collision: return "collision";
        case IkStatus::NoConvergence: return "no_convergence";
    }
    return "unknown";
}

// ---------- Cinematica inversa ----------
IkResult inverse(const Vec3& target, const float* seedDeg, const Workspace& ws, float tolMm) {
    if (!usable(target) || !usable(seedDeg) || !(tolMm > 0)) return invalidInput();

    // Millimetri -> unita' da 100 mm: residui e Jacobiano restano attorno a 1, dove i float lavorano bene
    constexpr float UNIT = 0.01f;
    auto eval = [&](const float* deg, Lsq& q) {
        Pose pose;
        forward(deg, pose);
        const Vec3& p = pose.joint[NUM_JOINTS];
        Vec3 col[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) col[i] = mul(linearColumn(pose, p, i), UNIT);
        const Vec3 r = mul(sub(p, target), UNIT);
        float row[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) row[i] = col[i].x;
        q.addRow(row, r.x, 1);
        for (int i = 0; i < NUM_JOINTS; i++) row[i] = col[i].y;
        q.addRow(row, r.y, 1);
        for (int i = 0; i < NUM_JOINTS; i++) row[i] = col[i].z;
        q.addRow(row, r.z, 1);
    };
    const float stop = tolMm * UNIT * 0.99f;  // margine sull'arrotondamento del controllo finale

    IkResult best;
    best.posErrMm = INFINITY;
    int iterations = 0;
    bool onlyCollides = ws.pointBlocked(target);
    for (int s = -1; s < NUM_SEEDS && iterations < MAX_TOTAL_ITER; s++) {
        float deg[NUM_JOINTS];
        clampToLimits(s < 0 ? seedDeg : SEEDS[s], deg);
        iterations += descend(deg, eval, std::min(40, MAX_TOTAL_ITER - iterations), stop * stop);

        Pose pose;
        forward(deg, pose);
        const float err = norm(sub(pose.joint[NUM_JOINTS], target));
        if (err < best.posErrMm) {
            best.posErrMm = err;
            std::copy(deg, deg + NUM_JOINTS, best.deg);
        }
        if (onlyCollides) break;  // punto dentro un ostacolo: inutile provare altri semi
        if (err > tolMm) continue;
        if (!ws.poseBlocked(pose)) {
            best.status = IkStatus::Ok;
            best.posErrMm = err;
            std::copy(deg, deg + NUM_JOINTS, best.deg);
            break;
        }
        best.status = IkStatus::Collision;
    }
    if (onlyCollides) best.status = IkStatus::Collision;
    best.iterations = iterations;
    return best;
}

// ---------- Guarda li' ----------
IkResult lookAt(const Vec3& point, const Vec3& upBase, const float* seedDeg, const float* preferredDeg,
                const Workspace& ws, const CameraConfig& cam, float tolDeg) {
    if (!usable(point) || !usable(upBase) || !usable(seedDeg) || !usable(preferredDeg) || !(tolDeg > 0))
        return invalidInput();
    const float upNorm = norm(upBase);
    if (upNorm < 1e-3f) return invalidInput();
    const Vec3 up = mul(upBase, 1.0f / upNorm);
    const float upSign = cam.upSign < 0 ? -1.0f : 1.0f;

    float start[NUM_JOINTS], preferred[NUM_JOINTS];
    clampToLimits(seedDeg, start);
    clampToLimits(preferredDeg, preferred);
    Pose pose;
    forward(start, pose);
    if (norm(sub(point, pose.joint[NUM_JOINTS])) < MIN_VIEW_MM) return invalidInput();  // direzione indefinita

    // aimOnly: rifinitura del solo puntamento, perche' i termini secondari lo spostano di qualche decimo
    auto makeEval = [&](bool aimOnly) {
        return [&, aimOnly](const float* deg, Lsq& q) {
            Pose ps;
            forward(deg, ps);
            const View v = look(ps, point, up, upSign);
            const float uy = dot(v.u, ps.ey), uz = dot(v.u, ps.ez);
            const float s = std::sqrt(uy * uy + uz * uz);
            // Residuo = angolo intero, non il suo seno: altrimenti un punto alle spalle sembrerebbe centrato
            const float k = s > 1e-4f ? v.aim / s : 1.0f;
            float rowY[NUM_JOINTS], rowZ[NUM_JOINTS], rowRoll[NUM_JOINTS], rowCos[NUM_JOINTS];
            for (int i = 0; i < NUM_JOINTS; i++) {
                const Vec3 w = mul(ps.axis[i], JOINTS[i].scale);
                const Vec3 dey = cross(w, ps.ey), dez = cross(w, ps.ez);
                // Muovendosi, la camera cambia anche la direzione del punto (conta per i punti vicini)
                const Vec3 dp = linearColumn(ps, ps.joint[NUM_JOINTS], i);
                const Vec3 du = mul(sub(mul(v.u, dot(v.u, dp)), dp), 1.0f / v.dist);
                rowY[i] = dot(dey, v.u) + dot(ps.ey, du);
                rowZ[i] = dot(dez, v.u) + dot(ps.ez, du);
                rowCos[i] = dot(cross(w, ps.ex), v.u) + dot(ps.ex, du);
                if (v.h > 1e-3f) rowRoll[i] = (v.rz * dot(up, dey) - v.ry * upSign * dot(up, dez)) / v.h;
            }
            // Derivata dell'angolo intero: la parte radiale e' d(aim), quella tangenziale scala con k.
            // d(aim) si ricava dal seno vicino a 0 e 180 gradi e dal coseno vicino a 90, dove l'altro degenera.
            if (s > 1e-4f) {
                const float cy = uy / s, cz = uz / s, c = dot(ps.ex, v.u);
                for (int i = 0; i < NUM_JOINTS; i++) {
                    const float radial = s > 0.5f ? -rowCos[i] / s : (cy * rowY[i] + cz * rowZ[i]) / c;
                    const float tangential = k * (cy * rowZ[i] - cz * rowY[i]);
                    rowY[i] = radial * cy - tangential * cz;
                    rowZ[i] = radial * cz + tangential * cy;
                }
            }
            q.addRow(rowY, k * uy, 1);
            q.addRow(rowZ, k * uz, 1);
            if (aimOnly) return;
            // Il peso sfuma con h: guardando quasi in verticale l'orizzonte perde significato
            if (v.h > 1e-3f) q.addRow(rowRoll, v.h * v.roll, W_ROLL);
            for (int i = 0; i < NUM_JOINTS; i++) q.addDiagonal(i, (deg[i] - preferred[i]) * DEG, W_PREF);
        };
    };

    constexpr float ROLL_OK = 5 * DEG;     // orizzonte accettabile: ci si tiene la soluzione vicina alla posa attuale
    constexpr float ROLL_GAIN = 10 * DEG;  // cambiare configurazione deve valerne la pena
    IkResult best;
    best.aimErrDeg = INFINITY;
    float bestRoll = INFINITY;
    int iterations = 0;
    for (int s = -2; s < NUM_SEEDS && iterations < MAX_TOTAL_ITER; s++) {
        float deg[NUM_JOINTS];
        clampToLimits(s == -2 ? start : (s == -1 ? preferred : SEEDS[s]), deg);
        iterations += descend(deg, makeEval(false), std::min(30, MAX_TOTAL_ITER - iterations), 0.0f);
        constexpr float FINE = 0.05f * DEG;
        iterations += descend(deg, makeEval(true), 6, FINE * FINE);

        forward(deg, pose);
        const View v = look(pose, point, up, upSign);
        const bool aimed = v.aim <= tolDeg * DEG && norm(sub(point, pose.joint[NUM_JOINTS])) >= MIN_VIEW_MM;
        const bool free = aimed && !ws.poseBlocked(pose);
        const float roll = std::fabs(v.roll);

        bool take;
        if (free) take = best.status != IkStatus::Ok || roll < bestRoll - ROLL_GAIN;
        else if (best.status == IkStatus::Ok) take = false;
        else if (aimed) take = best.status != IkStatus::Collision;
        else take = best.status == IkStatus::NoConvergence && v.aim / DEG < best.aimErrDeg;
        if (take) {
            best.status = free ? IkStatus::Ok : (aimed ? IkStatus::Collision : IkStatus::NoConvergence);
            std::copy(deg, deg + NUM_JOINTS, best.deg);
            best.aimErrDeg = v.aim / DEG;
            best.rollErrDeg = roll / DEG;
            bestRoll = roll;
        }
        if (free && roll <= ROLL_OK) break;
    }
    best.iterations = iterations;
    return best;
}

}  // namespace arm
