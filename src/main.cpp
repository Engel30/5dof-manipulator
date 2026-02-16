#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_NeoPixel.h>
#include "RobotController.h"
#include "Kinematics.h"
#include "WebInterface.h"

// --- CONFIGURAZIONE WIFI (MODIFICA QUI) ---
const char* ssid = "WiFi LiboHouse";
const char* password = "internetwifi123";
const char* robot_name = "esp32-manipolatore";

// --- CONFIGURAZIONE HARDWARE ---
#define RGB_LED_PIN 48
Adafruit_NeoPixel statusLed(1, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);

RobotController robot;
Kinematics kinematics;
WebInterface web(&robot, &kinematics);

// I2C Pin (Standard ESP32-S3)
#define I2C_SDA 8
#define I2C_SCL 9

TaskHandle_t ControlTask;

void setLedColor(uint8_t r, uint8_t g, uint8_t b) {
  statusLed.setPixelColor(0, statusLed.Color(r, g, b));
  statusLed.show();
}

// --- TASK CORE 1: CONTROLLO REAL-TIME (50Hz) ---
void controlLoop(void * parameter) {
  const TickType_t xFrequency = pdMS_TO_TICKS(20); 
  TickType_t xLastWakeTime = xTaskGetTickCount();

  for(;;)
 {
    robot.update();
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  
  statusLed.begin();
  statusLed.setBrightness(20);
  setLedColor(50, 50, 0); // Giallo: Booting

  Serial.println("\n\n=== MANIPOLATORE 5-DOF - ESP32-S3 CORE ===");

  // 1. PCA9685 Initialization
  if (robot.begin(I2C_SDA, I2C_SCL)) {
    Serial.println("[INIT] PCA9685 OK");
  } else {
    Serial.println("[WARN] PCA9685 NON trovata (Simulation Mode)");
  }

  // 2. WiFi Connection
  WiFi.setHostname(robot_name);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.printf("[WIFI] Connessione a %s ", ssid); 

  int timeout = 0;
  bool toggle = false;
  while (WiFi.status() != WL_CONNECTED && timeout < 40) {
    delay(500);
    Serial.print(".");
    setLedColor(toggle ? 100 : 0, toggle ? 100 : 0, 0);
    toggle = !toggle;
    timeout++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n[OK] WiFi Connesso!");
    Serial.printf("[WIFI] IP: http://%s\n", WiFi.localIP().toString().c_str());
    setLedColor(0, 150, 0); 
  } else {
    Serial.println("\n[WARN] WiFi non connesso");
    setLedColor(100, 50, 0);
  }

  // 3. Web Interface
  web.begin();

  // 4. Start Control Task
  xTaskCreatePinnedToCore(controlLoop, "ControlTask", 8192, NULL, 5, &ControlTask, 1); // Stack aumentato per sicurezza
  
  Serial.println("[SYS] Sistema Pronto.");
  robot.resetToZero();
}

void loop() {
  // --- CORE 0: GESTIONE WIFI & WEB ---
  
  static unsigned long last_broadcast = 0;
  
  // Invia stato al browser ogni 100ms (10Hz)
  if (millis() - last_broadcast > 100) {
    web.broadcastStatus();
    last_broadcast = millis();
  }

  // Riconnessione WiFi se persa
  if (WiFi.status() != WL_CONNECTED) {
    setLedColor(150, 0, 0);
    WiFi.reconnect();
    delay(2000);
  } else {
     // Heartbeat verde
     // (Rimosso per non interferire coi colori di stato)
  }

  delay(5); 
}