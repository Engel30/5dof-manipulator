#pragma once
// Driver minimo del PCA9685: ogni transazione I2C e' controllata. Lo usa un solo task (quello di controllo).
#include <Arduino.h>

class Pca9685 {
public:
    enum class Health { Ok, NoAnswer, Lost };  // Lost: risponde, ma ha perso la configurazione (si e' resettato)

    struct LineTest {
        bool done = false;
        bool sda = false, scl = false;  // livello con pull-down interno: HIGH = pull-up esterno alimentato
    };

    Pca9685(int sda, int scl, uint8_t address) : sda_(sda), scl_(scl), address_(address) {}

    enum class Channel { Off, Pulsing, Unreadable, Foreign };  // Foreign: acceso, ma non come lo accende questo firmware

    void startBus();
    void stopBus();
    // Solo a bus fermo, e mai con i servo accesi.
    LineTest testPullups();
    bool sdaHigh() const;
    bool sclHigh() const;

    bool init();                                // spegne tutti i canali e configura; lascia il chip pronto
    // onset: ritardo dell'impulso nel periodo, in conteggi. Diverso da 0 = impulso di prova, che readChannel dice Foreign
    bool setCount(uint8_t channel, uint16_t count, uint8_t onset = 0);
    Channel readChannel(uint8_t channel, uint16_t& count);
    bool allOff();                              // bit full-off: toglie gli impulsi anche se il chip resta sveglio
    Health check();
    bool readRegister(uint8_t reg, uint8_t& value);
    bool probe(uint8_t address);

    uint8_t address() const { return address_; }

private:
    bool write(const uint8_t* data, size_t len);
    bool read(uint8_t reg, uint8_t* data, size_t len);
    void freeBus();

    int sda_, scl_;
    uint8_t address_;
};
