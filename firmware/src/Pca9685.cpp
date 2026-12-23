#include "Pca9685.h"

#include <Wire.h>
#include <driver/gpio.h>

#include "Pwm.h"

namespace {
constexpr uint8_t REG_MODE1 = 0x00;
constexpr uint8_t REG_MODE2 = 0x01;
constexpr uint8_t REG_LED0 = 0x06;
constexpr uint8_t REG_ALL_LED = 0xFA;
constexpr uint8_t REG_PRESCALE = 0xFE;
constexpr uint8_t MODE1_SLEEP = 0x10;
constexpr uint8_t MODE1_RUN = 0x20;      // auto-increment; ALLCALL spento, cosi' il chip risponde solo al suo indirizzo
constexpr uint8_t MODE1_RESTART = 0x80;  // puo' leggersi a 1: non fa parte della configurazione
constexpr uint8_t MODE2_TOTEM = 0x04;
constexpr uint8_t FULL_OFF = 0x10;

// 100 kHz: cinque servo costano ~3 ms per ciclo e il margine sui cavi lunghi e' migliore che a 400 kHz.
constexpr uint32_t I2C_HZ = 100000;
constexpr uint16_t I2C_TIMEOUT_MS = 8;  // meno di un ciclo di controllo
}  // namespace

// Se l'ESP si e' riavviato a meta' di una scrittura il chip aspetta ancora dei bit. I clock di recupero del driver I2C
// glieli darebbero (tutti a 1: registri sporchi, servo che scatta). Un START seguito da STOP azzera invece la sua
// logica di bus senza scrivere nulla; si danno clock solo finche' e' lui a tenere bassa SDA.
void Pca9685::freeBus() {
    const gpio_num_t sda = static_cast<gpio_num_t>(sda_), scl = static_cast<gpio_num_t>(scl_);
    for (gpio_num_t pin : {sda, scl}) {
        pinMode(pin, INPUT_PULLUP);
        gpio_set_level(pin, 1);  // prima di abilitare l'uscita, per non creare un impulso basso
        gpio_set_direction(pin, GPIO_MODE_INPUT_OUTPUT_OD);
    }
    delayMicroseconds(10);
    for (int i = 0; i < 9 && gpio_get_level(sda) == 0; i++) {
        gpio_set_level(scl, 0);
        delayMicroseconds(10);
        gpio_set_level(scl, 1);
        delayMicroseconds(10);
    }
    gpio_set_level(sda, 0);
    delayMicroseconds(10);
    gpio_set_level(sda, 1);
    delayMicroseconds(10);
}

void Pca9685::startBus() {
    freeBus();
    Wire.begin(sda_, scl_, I2C_HZ);
    Wire.setTimeOut(I2C_TIMEOUT_MS);
}

void Pca9685::stopBus() { Wire.end(); }

Pca9685::LineTest Pca9685::testPullups() {
    LineTest t;
    pinMode(sda_, INPUT_PULLDOWN);
    pinMode(scl_, INPUT_PULLDOWN);
    delay(2);
    t.sda = digitalRead(sda_) == HIGH;
    t.scl = digitalRead(scl_) == HIGH;
    t.done = true;
    pinMode(sda_, INPUT_PULLUP);
    pinMode(scl_, INPUT_PULLUP);
    return t;
}

// gpio_get_level e non digitalRead: i pin sono assegnati alla periferica I2C e digitalRead darebbe sempre 0.
bool Pca9685::sdaHigh() const { return gpio_get_level(static_cast<gpio_num_t>(sda_)) == 1; }
bool Pca9685::sclHigh() const { return gpio_get_level(static_cast<gpio_num_t>(scl_)) == 1; }

bool Pca9685::write(const uint8_t* data, size_t len) {
    Wire.beginTransmission(address_);
    const bool queued = Wire.write(data, len) == len;
    return Wire.endTransmission() == 0 && queued;
}

bool Pca9685::read(uint8_t reg, uint8_t* data, size_t len) {
    Wire.beginTransmission(address_);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address_, len) != len) return false;
    for (size_t i = 0; i < len; i++) data[i] = static_cast<uint8_t>(Wire.read());
    return true;
}

bool Pca9685::readRegister(uint8_t reg, uint8_t& value) { return read(reg, &value, 1); }

// Da usare solo dopo check() == Ok: conta sull'auto-increment. Due letture uguali, perche' da qui nasce la posa del
// braccio e l'I2C non ha controllo d'errore.
Pca9685::Channel Pca9685::readChannel(uint8_t channel, uint16_t& count) {
    uint8_t a[4], b[4];
    const uint8_t reg = static_cast<uint8_t>(REG_LED0 + 4 * channel);
    if (!read(reg, a, 4) || !read(reg, b, 4) || memcmp(a, b, 4) != 0) return Channel::Unreadable;
    if (a[3] & FULL_OFF) return Channel::Off;
    count = static_cast<uint16_t>(a[2] | (a[3] & 0x0F) << 8);
    uint8_t mode2 = 0;
    if (!readRegister(REG_MODE2, mode2)) return Channel::Unreadable;
    return a[0] == 0 && a[1] == 0 && mode2 == MODE2_TOTEM ? Channel::Pulsing : Channel::Foreign;
}

bool Pca9685::probe(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission() == 0;
}

bool Pca9685::allOff() {
    // Un registro solo: funziona anche se l'auto-increment non e' ancora attivo.
    const uint8_t off[] = {REG_ALL_LED + 3, FULL_OFF};
    return write(off, sizeof(off));
}

bool Pca9685::init() {
    // Prima gli impulsi spenti: il chip potrebbe essere rimasto acceso durante un riavvio dell'ESP.
    if (!allOff()) return false;
    const uint8_t sleep[] = {REG_MODE1, MODE1_RUN | MODE1_SLEEP};  // il prescale si scrive solo in sleep
    const uint8_t prescale[] = {REG_PRESCALE, pwm::PRESCALE};
    const uint8_t run[] = {REG_MODE1, MODE1_RUN, MODE2_TOTEM};
    if (!write(sleep, sizeof(sleep)) || !write(prescale, sizeof(prescale)) || !write(run, sizeof(run))) return false;
    delayMicroseconds(600);  // avvio oscillatore: 500 us da datasheet
    return check() == Health::Ok;
}

bool Pca9685::setCount(uint8_t channel, uint16_t count, uint8_t onset) {
    count = static_cast<uint16_t>(count + onset);
    const uint8_t data[] = {static_cast<uint8_t>(REG_LED0 + 4 * channel), onset, 0, static_cast<uint8_t>(count & 0xFF),
                            static_cast<uint8_t>((count >> 8) & 0x0F)};
    return write(data, sizeof(data));
}

Pca9685::Health Pca9685::check() {
    // Due letture prima di dichiarare un reset: un bit disturbato non deve far cadere il braccio.
    for (int attempt = 0; attempt < 2; attempt++) {
        uint8_t mode1 = 0, prescale = 0;
        if (!readRegister(REG_MODE1, mode1) || !readRegister(REG_PRESCALE, prescale)) return Health::NoAnswer;
        if ((mode1 & ~MODE1_RESTART) == MODE1_RUN && prescale == pwm::PRESCALE) return Health::Ok;
    }
    return Health::Lost;
}
