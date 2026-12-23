// Avvio e lavori non critici: WiFi, seriale, LED, invio dello stato. Il controllo gira nel suo task (Controller)
// e parte per primo: il braccio e' gestito anche se il WiFi non c'e'.
#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>

#include "Commander.h"
#include "Controller.h"
#include "WebInterface.h"
#include "secrets.h"

#ifndef API_TOKEN
#define API_TOKEN ""  // secrets.h scritto prima che esistesse il token
#endif

namespace {

constexpr const char* HOSTNAME = "esp32-manipolatore";
constexpr int PIN_LED = 48;
constexpr uint32_t STATUS_MS = 100;
constexpr uint32_t WIFI_RETRY_MS = 20000;

Controller controller;
Commander commander;
WebInterface web;
SemaphoreHandle_t serialLock;

// Una riga intera o niente: senza un PC che legge si scarta, non si aspetta.
void serialLine(const char* text, size_t len) {
    if (xSemaphoreTake(serialLock, pdMS_TO_TICKS(20)) != pdTRUE) return;
    if (Serial.availableForWrite() >= static_cast<int>(len + 1)) {
        Serial.write(reinterpret_cast<const uint8_t*>(text), len);
        Serial.write('\n');
    }
    xSemaphoreGive(serialLock);
}

// Messaggi per persone: iniziano con '#', cosi' un programma li distingue dal JSON.
void logLine(const char* format, ...) __attribute__((format(printf, 1, 2)));
void logLine(const char* format, ...) {
    char text[200] = "# ";
    va_list args;
    va_start(args, format);
    vsnprintf(text + 2, sizeof(text) - 2, format, args);
    va_end(args);
    serialLine(text, strlen(text));
}

void readSerial() {
    static char line[protocol::MAX_MESSAGE + 1];
    static size_t len = 0;
    for (int budget = 1024; budget > 0 && Serial.available() > 0; budget--) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            // Una riga troppo lunga arriva con MAX_MESSAGE+1 byte: la rifiuta il parser
            if (len > 0) commander.receive(line, len, ORIGIN_SERIAL);
            len = 0;
        } else if (len < sizeof(line)) {
            line[len++] = c;
        }
    }
}

void updateWifi(uint32_t now) {
    static bool connected = false, mdns = false;
    static uint32_t retryAt = now + WIFI_RETRY_MS;  // il primo tentativo parte in setup()
    if (WiFi.status() == WL_CONNECTED) {
        if (!connected) {
            connected = true;
            if (!mdns) {
                mdns = MDNS.begin(HOSTNAME);
                if (mdns) MDNS.addService("http", "tcp", 80);
            }
            logLine("WiFi connesso: http://%s.local (%s)", HOSTNAME, WiFi.localIP().toString().c_str());
        }
        retryAt = now + WIFI_RETRY_MS;
        return;
    }
    if (connected) {
        connected = false;
        logLine("WiFi perso");
    }
    // Il core si riconnette da solo; questo copre i casi in cui rinuncia (es. password rifiutata una volta)
    if (static_cast<int32_t>(now - retryAt) >= 0) {
        retryAt = now + WIFI_RETRY_MS;
        WiFi.disconnect();
        WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    }
}

// Colore = stato del braccio; lampeggio = WiFi assente
void updateLed(uint32_t now, State state) {
    struct Color { uint8_t r, g, b; };
    static Color shown = {1, 1, 1};
    Color c = {0, 0, 12};                                  // disarmed: blu
    if (state == State::Arming) c = {12, 10, 0};           // giallo
    else if (state == State::Ready) c = {0, 14, 0};        // verde
    else if (state == State::Holding) c = {14, 5, 0};      // arancio
    else if (state == State::Fault) c = {30, 0, 0};        // rosso
    if (WiFi.status() != WL_CONNECTED && (now / 500) % 2) c = {0, 0, 0};
    if (memcmp(&c, &shown, sizeof(c)) == 0) return;
    shown = c;
    rgbLedWrite(PIN_LED, c.r, c.g, c.b);
}

}  // namespace

void setup() {
    serialLock = xSemaphoreCreateMutex();
    Serial.setTxBufferSize(4096);
    Serial.setRxBufferSize(1024);
    Serial.begin(115200);
    Serial.setTxTimeoutMs(0);

    const StoredPose stored = Commander::loadPose();
    controller.begin(stored.deg, stored.moving ? "corrente mancata durante un moto: la posa salvata non vale" : "");
    commander.begin(controller, stored, API_TOKEN, [](Origin to, const char* json, size_t len) {
        if (to == ORIGIN_SERIAL) serialLine(json, len);
        else web.send(to, json, len);
    });

    WiFi.persistent(false);  // credenziali solo nel firmware, non anche in flash
    WiFi.setHostname(HOSTNAME);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);    // il risparmio energetico aggiunge fino a 100 ms di latenza
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    web.begin(HOSTNAME, [](const char* text, size_t len, uint32_t client) { commander.receive(text, len, client); });

    logLine("avvio, %s", controller.snapshot().state == State::Holding ? "posa ripresa dal PCA9685" : "servo spenti");
}

void loop() {
    static uint32_t statusAt = 0;
    static State lastState = State::Fault;
    static bool lastDriver = false;
    const uint32_t now = millis();

    readSerial();
    updateWifi(now);

    if (now - statusAt >= STATUS_MS) {
        statusAt = now;
        const Snapshot s = controller.snapshot();
        updateLed(now, s.state);
        if (s.state != lastState || s.driver != lastDriver) {
            logLine("stato %s, PCA9685 %s %s%s", toString(s.state), s.driver ? "presente" : "assente", s.fault, s.warning);
            lastState = s.state;
            lastDriver = s.driver;
        }
        char json[Commander::STATUS_MAX];
        const size_t len = commander.statusJson(json, sizeof(json));
        serialLine(json, len);
        web.broadcast(json, len);
        web.cleanup();
    }
    delay(2);
}
