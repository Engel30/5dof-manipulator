#include "Preferences.h"
#include "WiFi.h"
#include "Wire.h"
#include "driver/gpio.h"

namespace hal {
std::atomic<uint32_t> ms{0};
std::atomic<bool> button{false};
void (*sleep)(uint32_t) = nullptr;
std::recursive_mutex critical;
std::vector<char> nvs;
int nvsWrites = 0;
}  // namespace hal

FakeEsp ESP;
FakeWiFi WiFi;
FakeWire Wire;

static int modes[64];
void pinMode(int pin, int mode) { modes[pin] = mode; }
int digitalRead(int pin) {
    if (pin == 0) return hal::button ? LOW : HIGH;
    return modes[pin] == INPUT_PULLDOWN && !Wire.pca->powered ? LOW : HIGH;  // pull-up del modulo
}
int gpio_get_level(int) { return Wire.pca->powered ? 1 : 0; }
