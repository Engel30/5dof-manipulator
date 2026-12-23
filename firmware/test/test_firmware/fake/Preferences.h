#pragma once
#include "Arduino.h"
namespace hal {
extern std::vector<char> nvs;
extern int nvsWrites;
}
struct Preferences {
    bool begin(const char*, bool) { return true; }
    void end() {}
    size_t getBytesLength(const char*) { return hal::nvs.size(); }
    size_t getBytes(const char*, void* out, size_t n) { memcpy(out, hal::nvs.data(), n); return n; }
    size_t putBytes(const char*, const void* in, size_t n) {
        const char* p = static_cast<const char*>(in);
        hal::nvs.assign(p, p + n);
        hal::nvsWrites++;
        return n;
    }
};
