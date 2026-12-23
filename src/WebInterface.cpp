#include "WebInterface.h"

#include <ArduinoJson.h>
#include <WiFi.h>

#include <cstring>

#include "Installation.h"
#include "WebAssets.h"

namespace {

// Geometria e limiti per il gemello 3D: la pagina non ha copie proprie di questi numeri.
String buildConfig() {
    JsonDocument doc;
    JsonArray joints = doc["joints"].to<JsonArray>();
    for (const arm::JointConfig& c : arm::JOINTS) {
        JsonObject j = joints.add<JsonObject>();
        j["a"] = c.a;
        j["alpha"] = c.alpha;
        j["d"] = c.d;
        j["theta0"] = c.theta0;
        j["scale"] = c.scale;
        j["min"] = c.minDeg;
        j["max"] = c.maxDeg;
        j["rest"] = c.restDeg;
    }
    doc["floor"] = site::FLOOR_Z;
    JsonArray boxes = doc["boxes"].to<JsonArray>();
    for (const arm::Box& b : site::OBSTACLES) {
        JsonObject o = boxes.add<JsonObject>();
        const float lo[] = {b.min.x, b.min.y, b.min.z}, hi[] = {b.max.x, b.max.y, b.max.z};
        for (float v : lo) o["min"].add(v);
        for (float v : hi) o["max"].add(v);
    }
    String out;
    serializeJson(doc, out);
    return out;
}

// Gia' compresso e letto dalla flash a pezzi: in RAM passa solo il segmento TCP che si sta inviando.
void sendAsset(AsyncWebServerRequest* r, const WebAsset& asset) {
    const bool cached = r->header("If-None-Match") == asset.etag;
    AsyncWebServerResponse* response =
        cached ? r->beginResponse(304) : r->beginResponse(200, asset.type, asset.data, asset.size);
    if (!cached) response->addHeader("Content-Encoding", "gzip");
    response->addHeader("ETag", asset.etag);
    response->addHeader("Cache-Control", asset.immutable ? "public, max-age=31536000, immutable" : "no-cache");
    r->send(response);
}

}  // namespace

// Si risponde solo a chi ci chiama per nome (IP o mDNS), e un WebSocket aperto da un browser deve venire dalla nostra
// pagina: altrimenti un sito qualsiasi, aperto da un PC di casa, potrebbe muovere il braccio.
// I programmi (es. tools/braccio.py) non mandano Origin e passano.
bool WebInterface::allowed(AsyncWebServerRequest* request) const {
    const String ip = WiFi.localIP().toString();
    if (!protocol::hostAllowed(request->host().c_str(), ip.c_str(), mdnsName_.c_str())) return false;
    return !request->hasHeader("Origin") || request->header("Origin").equalsIgnoreCase("http://" + request->host());
}

void WebInterface::begin(const char* hostname, Receiver receiver) {
    receive_ = receiver;
    mdnsName_ = String(hostname) + ".local";
    config_ = buildConfig();
    ws_.handleHandshake([this](AsyncWebServerRequest* r) { return allowed(r); });
    ws_.onEvent([this](AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data, size_t len) {
        onEvent(client, type, arg, data, len);
    });
    server_.addHandler(&ws_);
    for (const WebAsset& asset : WEB_ASSETS)
        server_.on(AsyncURIMatcher::exact(asset.path), HTTP_GET, [this, &asset](AsyncWebServerRequest* r) {
            if (!allowed(r)) return r->send(403);
            sendAsset(r, asset);
        });
    server_.on("/config", HTTP_GET, [this](AsyncWebServerRequest* r) {
        if (!allowed(r)) return r->send(403);
        r->send(200, "application/json", config_);
    });
    server_.onNotFound([](AsyncWebServerRequest* r) { r->send(404, "text/plain", "non trovato"); });
    server_.begin();
}

WebInterface::Inbox* WebInterface::inbox(uint32_t client) {
    for (Inbox& b : inboxes_)
        if (b.client == client) return &b;
    return nullptr;
}

void WebInterface::onEvent(AsyncWebSocketClient* client, AwsEventType type, void* arg, const uint8_t* data, size_t len) {
    if (type == WS_EVT_CONNECT) {
        Inbox* box = inbox(0);
        if (!box) {
            client->close(1013, "troppi client");
            return;
        }
        box->client = client->id();
        box->len = 0;
        box->overflow = false;
        // Un client lento perde qualche messaggio di stato, non la connessione
        client->setCloseClientOnQueueFull(false);
        return;
    }
    Inbox* box = inbox(client->id());
    if (!box) return;
    if (type == WS_EVT_DISCONNECT) {
        box->client = 0;
        return;
    }
    if (type != WS_EVT_DATA) return;

    const AwsFrameInfo* info = static_cast<const AwsFrameInfo*>(arg);
    if (info->index == 0 && info->opcode != WS_CONTINUATION) {
        box->len = 0;
        box->overflow = false;
    }
    if (box->overflow || len > sizeof(box->text) - box->len) {
        box->overflow = true;
    } else {
        memcpy(box->text + box->len, data, len);
        box->len += len;
    }
    if (!info->final || info->index + len < info->len) return;  // ne manca ancora un pezzo

    if (info->message_opcode != WS_TEXT) return;
    if (box->overflow) {
        client->text("{\"type\":\"ack\",\"ok\":false,\"error\":\"messaggio troppo lungo\"}");
        return;
    }
    receive_(box->text, box->len, box->client);
}

void WebInterface::broadcast(const char* json, size_t len) { ws_.textAll(json, len); }

void WebInterface::send(uint32_t client, const char* json, size_t len) { ws_.text(client, json, len); }

void WebInterface::cleanup() { ws_.cleanupClients(MAX_CLIENTS); }
