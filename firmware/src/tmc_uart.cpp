#include "tmc_uart.h"
#include "pins.h"
#include "config.h"
#include <TMCStepper.h>

TmcUartManager TmcDrivers;

static constexpr float R_SENSE = 0.11f;

int8_t TmcUartManager::pinFor(MotorId id) const {
    switch (id) {
        case MotorId::THETA:  return Pins::M1_THETA_UART;
        case MotorId::SAND_R: return Pins::M2_SAND_R_UART;
        case MotorId::PEN_R:  return Pins::M3_PEN_R_UART;
    }
    return -1;
}

static void startSingleWireUart(int8_t pin) {
    Serial1.end();
    Serial1.begin(115200, SERIAL_8N1, pin, pin);
}

static void stopSingleWireUart(int8_t pin) {
    Serial1.end();
    pinMode(pin, INPUT);
}

bool TmcUartManager::probeDriver(MotorId id) {
    int8_t pin = pinFor(id);
    if (pin < 0) return false;
    startSingleWireUart(pin);
    TMC2208Stepper drv(&Serial1, R_SENSE);
    bool ok = (drv.test_connection() == 0);
    stopSingleWireUart(pin);
    _status.commsOk[(uint8_t)id] = ok;
    return ok;
}

bool TmcUartManager::configureDriver(MotorId id, uint16_t runMa, uint16_t holdMa, bool stealthChop) {
    int8_t pin = pinFor(id);
    if (pin < 0) return false;

    startSingleWireUart(pin);
    TMC2208Stepper drv(&Serial1, R_SENSE);
    drv.begin();
    drv.toff(5);
    drv.blank_time(24);
    drv.rms_current(runMa, (float)holdMa / (float)runMa);
    drv.microsteps(Config::MICROSTEPS);
    drv.intpol(true);
    drv.en_spreadCycle(!stealthChop);
    bool ok = (drv.test_connection() == 0);
    stopSingleWireUart(pin);

    uint8_t idx = (uint8_t)id;
    _status.commsOk[idx] = ok;
    _status.initialized[idx] = ok;
    return ok;
}

void TmcUartManager::begin(uint16_t runMa, uint16_t holdMa, bool stealthChop) {
    _status.runMa = runMa;
    _status.holdMa = holdMa;
    _status.stealthChop = stealthChop;
    for (int i = 0; i < 3; ++i) {
        bool ok = configureDriver((MotorId)i, runMa, holdMa, stealthChop);
        Serial.printf("TMC2208 M%d UART: %s\n", i + 1, ok ? "ok" : "no reply");
    }
}

void TmcUartManager::setCurrentAll(uint16_t runMa, uint16_t holdMa, bool stealthChop) {
    _status.runMa = runMa;
    _status.holdMa = holdMa;
    _status.stealthChop = stealthChop;
    for (int i = 0; i < 3; ++i) {
        configureDriver((MotorId)i, runMa, holdMa, stealthChop);
    }
}
