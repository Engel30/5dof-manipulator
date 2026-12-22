#pragma once
#include "Arduino.h"
struct FakeIp { String toString() { return "127.0.0.1"; } };
struct FakeWiFi {
    bool isConnected() { return true; }
    FakeIp localIP() { return {}; }
    int RSSI() { return -50; }
};
extern FakeWiFi WiFi;
