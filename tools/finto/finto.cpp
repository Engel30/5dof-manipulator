// Il firmware vero (Controller, Commander, Protocol, cinematica) su PC, contro il PCA9685 simulato dei test.
// Lo compila e lo avvia tools/braccio_finto.py. Righe "client<TAB>json" in ingresso e in uscita (client 0 = tutti).
// Oltre ai comandi del protocollo accetta quelli di scena: "!<TAB>bus 0|1" e "!<TAB>reset" (i 3,3 V mancano per un attimo).
#include <ArduinoJson.h>

#include <chrono>
#include <cstdio>
#include <iostream>
#include <mutex>
#include <thread>

#include "Commander.h"
#include "Installation.h"
#include "Wire.h"

// Dichiarata friend dal firmware per i test: qui serve allo stesso scopo
struct FirmwareTest {
    static void tick(Controller& c) { c.tick(hal::ms); }
    static void work(Commander& c) { c.run(); }
};

namespace {
FakePca pca;
Controller controller;
Commander commander;
std::mutex output;

void nap(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

void say(uint32_t client, const char* json, size_t len) {
    std::lock_guard<std::mutex> guard(output);
    printf("%u\t%.*s\n", client, static_cast<int>(len), json);
    fflush(stdout);
}

// Come buildConfig() in src/WebInterface.cpp, che dipende dal server web e qui non si puo' includere
void printConfig() {
    JsonDocument doc;
    for (const arm::JointConfig& c : arm::JOINTS) {
        JsonObject j = doc["joints"].add<JsonObject>();
        j["a"] = c.a; j["alpha"] = c.alpha; j["d"] = c.d; j["theta0"] = c.theta0; j["scale"] = c.scale;
        j["min"] = c.minDeg; j["max"] = c.maxDeg; j["rest"] = c.restDeg;
    }
    doc["floor"] = site::FLOOR_Z;
    for (const arm::Box& b : site::OBSTACLES) {
        JsonObject o = doc["boxes"].add<JsonObject>();
        for (float v : {b.min.x, b.min.y, b.min.z}) o["min"].add(v);
        for (float v : {b.max.x, b.max.y, b.max.z}) o["max"].add(v);
    }
    std::string text;
    serializeJson(doc, text);
    printf("config\t%s\n", text.c_str());
    fflush(stdout);
}
}  // namespace

int main(int argc, char** argv) {
    bool driver = true;
    std::string token;
    for (int i = 1; i < argc; i++) {
        const std::string arg = argv[i];
        if (arg == "--senza-pca") driver = false;
        else token = arg;
    }
    printConfig();
    pca.answers = driver;
    Wire.pca = &pca;
    hal::sleep = nap;
    hal::ms = 1000;
    const StoredPose pose = Commander::loadPose();
    controller.begin(pose.deg);
    commander.begin(controller, pose, token.c_str(), say);

    const auto start = std::chrono::steady_clock::now();
    std::thread([start] {
        for (;; nap(1))
            hal::ms = 1000 + static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now() - start).count());
    }).detach();
    std::thread([] { for (;; nap(20)) FirmwareTest::tick(controller); }).detach();
    std::thread([] { FirmwareTest::work(commander); }).detach();
    std::thread([] {
        for (;; nap(100)) {
            char json[Commander::STATUS_MAX];
            say(0, json, commander.statusJson(json, sizeof(json)));
        }
    }).detach();

    std::string line;
    while (std::getline(std::cin, line)) {
        const size_t tab = line.find('\t');
        if (tab == std::string::npos) continue;
        const std::string text = line.substr(tab + 1);
        if (line[0] != '!') commander.receive(text.data(), text.size(), std::stoul(line));
        else if (text == "bus 0") pca.answers = false;
        else if (text == "bus 1") pca.answers = true;
        else if (text == "reset") pca.reset();
    }
    _Exit(0);
}
