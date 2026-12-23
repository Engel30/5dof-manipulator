#pragma once
// Bus I2C con un modello del PCA9685: registri, auto-increment, sleep e bit full-off.
#include "Arduino.h"

struct FakePca {
    std::atomic<bool> answers{true};  // cavo dati collegato
    std::atomic<bool> powered{true};  // 3,3 V presenti
    uint8_t r[256];
    int writes = 0;       // byte scritti nei registri
    int failAfter = -1;   // >= 0: smette di rispondere dopo tante transazioni
    int glitches = 0;     // transazioni che falliscono una volta sola

    FakePca() { reset(); }
    void reset() {
        memset(r, 0, sizeof(r));
        r[0] = 0x11; r[1] = 0x04; r[0xFE] = 0x1E;
        for (int i = 0; i < 16; i++) r[9 + 4 * i] = 0x10;
    }
    bool transaction() {
        if (failAfter == 0) answers = false;
        if (failAfter > 0) failAfter--;
        if (glitches > 0) { glitches--; return false; }
        return answers && powered;
    }
    bool pulsing(int ch) const { return !(r[0] & 0x10) && !(r[9 + 4 * ch] & 0x10); }
    int count(int ch) const { return r[8 + 4 * ch] | (r[9 + 4 * ch] & 0x0F) << 8; }
    void set(uint8_t reg, uint8_t v) {
        writes++;
        if (reg == 0xFE && !(r[0] & 0x10)) return;  // prescale solo in sleep
        if (reg >= 0xFA && reg <= 0xFD) for (int i = 0; i < 16; i++) r[6 + 4 * i + (reg - 0xFA)] = v;
        else r[reg] = v;
    }
};

struct FakeWire {
    FakePca* pca = nullptr;
    std::vector<uint8_t> out;
    int address = 0;
    uint8_t reg = 0;
    bool up = false;

    void begin(int, int, uint32_t) { up = true; }
    void end() { up = false; }
    void setTimeOut(int) {}
    void beginTransmission(int a) { address = a; out.clear(); }
    size_t write(uint8_t v) { out.push_back(v); return 1; }
    size_t write(const uint8_t* p, size_t n) { out.insert(out.end(), p, p + n); return n; }
    int endTransmission(bool = true) {
        if (!up || address != 0x40 || !pca->transaction()) return 2;
        if (out.empty()) return 0;
        reg = out[0];
        for (size_t i = 1; i < out.size(); i++) {
            pca->set(reg, out[i]);
            if (pca->r[0] & 0x20) reg++;
        }
        return 0;
    }
    size_t requestFrom(int a, size_t n) { return up && a == 0x40 && pca->answers && pca->powered ? n : 0; }
    int read() {
        const uint8_t v = pca->r[reg];
        if (pca->r[0] & 0x20) reg++;
        return v;
    }
};
extern FakeWire Wire;
