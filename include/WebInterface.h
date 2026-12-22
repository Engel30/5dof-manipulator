#pragma once
// Pagina web, /config e WebSocket. Qui non si interpreta nulla: i messaggi completi vanno al Commander.
#include <ESPAsyncWebServer.h>

#include <functional>

#include "Protocol.h"

class WebInterface {
public:
    using Receiver = std::function<void(const char*, size_t, uint32_t client)>;

    void begin(const char* hostname, Receiver receiver);
    void broadcast(const char* json, size_t len);
    void send(uint32_t client, const char* json, size_t len);
    void cleanup();  // da chiamare ogni tanto: libera i client caduti

private:
    static constexpr int MAX_CLIENTS = 6;

    // Un messaggio puo' arrivare in piu' pezzi (frame spezzati o segmenti TCP): si ricompone per client.
    // Le callback girano tutte nel task AsyncTCP, quindi qui non serve un lock.
    struct Inbox {
        uint32_t client = 0;  // 0 = libero
        size_t len = 0;
        bool overflow = false;
        char text[protocol::MAX_MESSAGE];
    };

    void onEvent(AsyncWebSocketClient* client, AwsEventType type, void* arg, const uint8_t* data, size_t len);
    Inbox* inbox(uint32_t client);
    bool allowed(AsyncWebServerRequest* request) const;

    AsyncWebServer server_{80};
    AsyncWebSocket ws_{"/ws"};
    Receiver receive_;
    Inbox inboxes_[MAX_CLIENTS];
    String config_, mdnsName_;
};
