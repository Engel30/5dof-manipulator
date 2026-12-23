#include "Workspace.h"

#include <algorithm>
#include <cmath>

namespace arm {

namespace {

constexpr float PATH_STEP_MM = 10.0f;
constexpr float FINE_STEP_MM = 1.0f;     // passo minimo, vicino agli ostacoli e in fuga
constexpr float ESCAPE_TOL_MM = 0.02f;   // rumore numerico ammesso sulla penetrazione
constexpr float CONTACT_EPS = 1e-3f;  // mm: assorbe l'arrotondamento, a favore della sicurezza

bool finite(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

// Quanto x sporge dall'intervallo, con segno (0 se e' dentro)
float excess(float x, float lo, float hi) { return x < lo ? x - lo : (x > hi ? x - hi : 0.0f); }

float pointBoxDist2(const Vec3& p, const Box& b) {
    const float ex = excess(p.x, b.min.x, b.max.x);
    const float ey = excess(p.y, b.min.y, b.max.y);
    const float ez = excess(p.z, b.min.z, b.max.z);
    return ex * ex + ey * ey + ez * ez;
}

// Distanza^2 esatta segmento-box. Lungo il segmento la distanza^2 e' convessa e quadratica a tratti: la derivata e'
// lineare fra un attraversamento di faccia e il successivo, quindi basta trovare dove cambia segno e interpolare.
float segmentBoxDist2(const Vec3& from, const Vec3& to, const Box& box) {
    const float a[3] = {from.x, from.y, from.z};
    const float dir[3] = {to.x - from.x, to.y - from.y, to.z - from.z};
    const float lo[3] = {box.min.x, box.min.y, box.min.z}, hi[3] = {box.max.x, box.max.y, box.max.z};

    auto slope = [&](float t) {
        float s = 0;
        for (int k = 0; k < 3; k++) s += excess(a[k] + t * dir[k], lo[k], hi[k]) * dir[k];
        return s;
    };

    float t0 = 0, t1 = 1, s0 = slope(0), s1 = slope(1), t;
    if (s0 >= 0) t = 0;
    else if (s1 <= 0) t = 1;
    else {
        for (int k = 0; k < 3; k++) {
            if (dir[k] == 0) continue;
            for (float face : {lo[k], hi[k]}) {
                const float tf = (face - a[k]) / dir[k];
                if (!(tf > t0 && tf < t1)) continue;
                const float s = slope(tf);
                if (s < 0) { t0 = tf; s0 = s; }
                else { t1 = tf; s1 = s; }
            }
        }
        t = t0 + (t1 - t0) * (-s0 / (s1 - s0));
    }
    return pointBoxDist2({a[0] + t * dir[0], a[1] + t * dir[1], a[2] + t * dir[2]}, box);
}

// Profondita' di un segmento che tocca il box: spostamento minimo che li separa. Per due convessi si trova sulle
// normali della loro differenza di Minkowski: le tre facce del box e i prodotti spigolo x segmento.
float segmentBoxDepth(const Vec3& from, const Vec3& to, const Box& box) {
    const float a[3] = {from.x, from.y, from.z}, b[3] = {to.x, to.y, to.z};
    const float lo[3] = {box.min.x, box.min.y, box.min.z}, hi[3] = {box.max.x, box.max.y, box.max.z};
    float depth = INFINITY;
    for (int k = 0; k < 3; k++)
        depth = std::min(depth, std::min(std::max(a[k], b[k]) - lo[k], hi[k] - std::min(a[k], b[k])));
    for (int k = 0; k < 3; k++) {
        const int i = (k + 1) % 3, j = (k + 2) % 3;
        const float ni = -(b[j] - a[j]), nj = b[i] - a[i];  // asse k x direzione del segmento
        const float n = std::sqrt(ni * ni + nj * nj);
        if (n < 1e-3f) continue;
        const float reach = 0.5f * ((hi[i] - lo[i]) * std::fabs(ni) + (hi[j] - lo[j]) * std::fabs(nj));
        const float off = (a[i] - 0.5f * (lo[i] + hi[i])) * ni + (a[j] - 0.5f * (lo[j] + hi[j])) * nj;
        depth = std::min(depth, (reach - std::fabs(off)) / n);
    }
    return std::max(depth, 0.0f);
}

// Quanta strada puo' fare al massimo un punto del braccio lungo il percorso: somma di R_i * |dq_i|, con R_i la
// distanza massima dall'asse i. La d del giunto stesso corre lungo l'asse e non conta.
float travelBound(const float* fromDeg, const float* toDeg) {
    float total = 0, beyond = 0;  // beyond: lunghezza del braccio disteso oltre il giunto i
    for (int i = NUM_JOINTS - 1; i >= 0; i--) {
        const JointConfig& c = JOINTS[i];
        total += (beyond + std::fabs(c.a)) * std::fabs(c.scale * (toDeg[i] - fromDeg[i])) * DEG;
        beyond += std::sqrt(c.a * c.a + c.d * c.d);
    }
    return total;
}

}  // namespace

int pathSamples(const float* fromDeg, const float* toDeg, float maxStepMm) {
    if (!(maxStepMm > 0)) maxStepMm = PATH_STEP_MM;
    const float n = std::ceil(travelBound(fromDeg, toDeg) / maxStepMm);
    if (!(n > 1)) return 1;  // anche NaN: la posa non finita la rifiuta poi chi la controlla
    return static_cast<int>(std::min(n, 1e6f));
}

Workspace Workspace::bench() {
    Workspace ws;
    ws.setFloor(-70.0f);
    ws.addBox({{40.0f, -80.0f, -70.0f}, {210.0f, 80.0f, 0.0f}});
    return ws;
}

bool Workspace::addBox(const Box& b) {
    if (count_ >= MAX_BOXES || !finite(b.min) || !finite(b.max)) return false;
    // Angoli scambiati: si riordinano, un box "vuoto" sarebbe un ostacolo ignorato in silenzio
    boxes_[count_++] = {{std::min(b.min.x, b.max.x), std::min(b.min.y, b.max.y), std::min(b.min.z, b.max.z)},
                        {std::max(b.min.x, b.max.x), std::max(b.min.y, b.max.y), std::max(b.min.z, b.max.z)}};
    return true;
}

bool Workspace::pointBlocked(const Vec3& p, float margin) const {
    if (!finite(p)) return true;
    if (p.z - margin < floorZ_) return true;
    const float reach = margin + CONTACT_EPS;
    for (int i = 0; i < count_; i++)
        if (pointBoxDist2(p, boxes_[i]) <= reach * reach) return true;
    return false;
}

void Workspace::clearances(const Pose& pose, float* out) const {
    for (int i = 0; i <= count_; i++) out[i] = INFINITY;
    for (int j = 1; j <= NUM_JOINTS; j++) {
        if (!finite(pose.joint[j])) {
            for (int i = 0; i <= count_; i++) out[i] = -INFINITY;
            return;
        }
        // Il piano e' lineare: il punto piu' basso di un link e' sempre uno dei due estremi
        out[0] = std::min(out[0], pose.joint[j].z - radius_ - floorZ_);
    }
    for (int i = 0; i < count_; i++)
        for (int j = 1; j < NUM_JOINTS; j++) {
            const Vec3 &a = pose.joint[j], &b = pose.joint[j + 1];
            const float d2 = segmentBoxDist2(a, b, boxes_[i]);
            const float d = d2 > CONTACT_EPS * CONTACT_EPS ? std::sqrt(d2) : -segmentBoxDepth(a, b, boxes_[i]);
            out[i + 1] = std::min(out[i + 1], d - radius_);
        }
}

float Workspace::clearance(const float* deg) const {
    Pose pose;
    forward(deg, pose);
    float c[MAX_OBSTACLES];
    clearances(pose, c);
    return *std::min_element(c, c + count_ + 1);
}

bool Workspace::poseBlocked(const Pose& pose) const {
    float c[MAX_OBSTACLES];
    clearances(pose, c);
    return *std::min_element(c, c + count_ + 1) <= CONTACT_EPS;
}

bool Workspace::poseBlocked(const float* deg) const { return clearance(deg) <= CONTACT_EPS; }

// Avanzamento conservativo. Se un tratto muove il braccio al massimo di h, un contatto a meta' richiederebbe
// clearance(inizio) + clearance(fine) < h: quando la somma basta il tratto e' libero per intero, non solo ai campioni.
// Equivale a gonfiare il raggio di mezzo passo, ma senza vietare partenze e arrivi vicini a un ostacolo: li' il
// passo si accorcia. Lontano dagli ostacoli invece si allunga fino alla distanza disponibile.
bool Workspace::pathBlocked(const float* fromDeg, const float* toDeg) const {
    float largest = 0;
    for (int j = 0; j < NUM_JOINTS; j++) {
        if (!std::isfinite(fromDeg[j]) || !std::isfinite(toDeg[j])) return true;
        largest = std::max(largest, std::fabs(toDeg[j] - fromDeg[j]));
    }
    if (largest > 3600.0f) return true;  // input assurdo: niente cicli lunghissimi
    if (poseBlocked(toDeg)) return true;  // il rifiuto piu' comune, e costa una posa sola

    const int n = count_ + 1;
    const float total = travelBound(fromDeg, toDeg);
    int budget = 3 * pathSamples(fromDeg, toDeg, PATH_STEP_MM) + 64;  // tempo limitato: oltre, si rifiuta
    Pose pose;
    float now[MAX_OBSTACLES], next[MAX_OBSTACLES], best[MAX_OBSTACLES];
    forward(fromDeg, pose);
    clearances(pose, now);
    std::copy(now, now + n, best);

    float done = 0;
    while (done < total) {
        float h = total;
        for (int i = 0; i < n; i++) {
            const bool inside = now[i] <= CONTACT_EPS;
            h = std::min(h, inside ? std::max(FINE_STEP_MM, std::min(PATH_STEP_MM, -now[i] * 0.25f))
                                   : std::max(PATH_STEP_MM, now[i]));
        }
        for (;;) {
            if (budget-- <= 0) return true;
            const bool last = done + h >= total;
            const float t = last ? 1.0f : (done + h) / total;
            const float moved = last ? total - done : h;
            float deg[NUM_JOINTS];
            for (int j = 0; j < NUM_JOINTS; j++) deg[j] = fromDeg[j] + t * (toDeg[j] - fromDeg[j]);
            forward(deg, pose);
            clearances(pose, next);

            // Ogni ostacolo per conto suo: uscire da uno non autorizza a entrare in un altro
            bool ok = true;
            for (int i = 0; i < n && ok; i++) {
                if (now[i] > CONTACT_EPS) ok = next[i] > CONTACT_EPS && now[i] + next[i] >= moved;
                else ok = next[i] >= best[i] - ESCAPE_TOL_MM;  // dal migliore, non dal precedente: niente deriva
            }
            if (ok) {
                done = last ? total : done + h;
                break;
            }
            if (h <= FINE_STEP_MM) return true;
            h = std::max(FINE_STEP_MM, h * 0.5f);
        }
        for (int i = 0; i < n; i++) {
            now[i] = next[i];
            best[i] = std::max(best[i], next[i]);
        }
    }
    return false;
}

}  // namespace arm
