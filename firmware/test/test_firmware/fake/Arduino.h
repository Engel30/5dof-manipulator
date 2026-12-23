#pragma once
// Quel poco di Arduino e FreeRTOS che serve per far girare su PC la logica vera del firmware.
// Il tempo scorre solo quando il test (o un vTaskDelay del firmware) lo fa avanzare: vedi hal::sleep.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

using std::max;
using std::min;

namespace hal {
extern std::atomic<uint32_t> ms;
extern std::atomic<bool> button;
extern void (*sleep)(uint32_t ms);
extern std::recursive_mutex critical;
}  // namespace hal

inline uint32_t millis() { return hal::ms; }
inline void delay(uint32_t) {}
inline void delayMicroseconds(unsigned) {}
enum { LOW, HIGH, INPUT_PULLUP, INPUT_PULLDOWN };
void pinMode(int pin, int mode);
int digitalRead(int pin);

struct FakeQueue {
    size_t capacity, size;
    std::deque<std::vector<char>> items;
    std::mutex lock;
};
using QueueHandle_t = FakeQueue*;
using TickType_t = uint32_t;
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m), hal::critical.lock())
#define portEXIT_CRITICAL(m) ((void)(m), hal::critical.unlock())
#define pdTRUE 1
#define pdMS_TO_TICKS(x) (x)

inline void vTaskDelay(uint32_t ms) { hal::sleep(ms); }
inline void vTaskDelayUntil(TickType_t*, uint32_t ms) { hal::sleep(ms); }
inline TickType_t xTaskGetTickCount() { return millis(); }
inline int xTaskCreatePinnedToCore(void (*)(void*), const char*, int, void*, int, void*, int) { return pdTRUE; }

inline QueueHandle_t xQueueCreate(size_t capacity, size_t size) {
    auto* q = new FakeQueue;
    q->capacity = capacity;
    q->size = size;
    return q;
}
inline int xQueueSend(QueueHandle_t q, const void* item, int) {
    std::lock_guard<std::mutex> guard(q->lock);
    if (q->items.size() >= q->capacity) return 0;
    const char* p = static_cast<const char*>(item);
    q->items.emplace_back(p, p + q->size);
    return pdTRUE;
}
inline int xQueuePeek(QueueHandle_t q, void* item, int) {
    std::lock_guard<std::mutex> guard(q->lock);
    if (q->items.empty()) return 0;
    memcpy(item, q->items.front().data(), q->size);
    return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* item, int wait) {
    for (;; wait--) {
        {
            std::lock_guard<std::mutex> guard(q->lock);
            if (!q->items.empty()) {
                memcpy(item, q->items.front().data(), q->size);
                q->items.pop_front();
                return pdTRUE;
            }
        }
        if (wait <= 0) return 0;
        vTaskDelay(1);
    }
}

struct String : std::string {
    using std::string::string;
    String() {}
    String(const std::string& s) : std::string(s) {}
    size_t write(uint8_t c) { push_back(static_cast<char>(c)); return 1; }
    size_t write(const uint8_t* p, size_t n) { append(reinterpret_cast<const char*>(p), n); return n; }
};
inline String operator+(const String& a, const char* b) { return String(static_cast<const std::string&>(a) + b); }

struct FakeEsp {
    int getFreeHeap() { return 1; }
    int getMinFreeHeap() { return 1; }
};
extern FakeEsp ESP;
inline float temperatureRead() { return 40; }
enum { ESP_RST_POWERON, ESP_RST_SW, ESP_RST_PANIC, ESP_RST_INT_WDT, ESP_RST_TASK_WDT, ESP_RST_WDT, ESP_RST_BROWNOUT, ESP_RST_USB };
inline int esp_reset_reason() { return ESP_RST_POWERON; }
inline int64_t esp_timer_get_time() { return static_cast<int64_t>(millis()) * 1000; }
