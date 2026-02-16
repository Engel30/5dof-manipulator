#ifndef WEB_INTERFACE_H
#define WEB_INTERFACE_H

#include <Arduino.h>
#include <ESPAsyncWebServer.h>
#include <AsyncTCP.h>
#include <ArduinoJson.h>
#include "RobotController.h"
#include "Kinematics.h"

// Definiamo qui il sito web come stringhe raw (dichiarazione extern)
extern const char index_html[];
// main_js rimosso perché integrato in index_html

class WebInterface {
public:
    WebInterface(RobotController* robot, Kinematics* kinematics);
    
    void begin();
    void broadcastStatus();

private:
    AsyncWebServer _server;
    AsyncWebSocket _ws;
    RobotController* _robot;
    Kinematics* _kinematics;

    void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len);
    void handleWebSocketMessage(void *arg, uint8_t *data, size_t len);
}; 

#endif
