#include "pins.h"
#include "io_ctrl.h"
#include <Wire.h>

IoController HardwareIo;

void IoController::begin() {
    pinMode(Pins::HALL_THETA,  INPUT_PULLUP);
    pinMode(Pins::HALL_SAND_R, INPUT_PULLUP);
    pinMode(Pins::HALL_PEN_R,  INPUT_PULLUP);
    pinMode(Pins::SW_DOCK,     INPUT_PULLUP);

    pinMode(Pins::BTN_HOME,    INPUT_PULLUP);
    pinMode(Pins::BTN_RUN,     INPUT_PULLUP);
    pinMode(Pins::BTN_MODE,    INPUT_PULLUP);

    _dockRawLast = (digitalRead(Pins::SW_DOCK) == LOW);
    _snap.bridgeDocked = _dockRawLast;

    Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL, 100000UL);
    scanI2C();
}

void IoController::scanI2C() {
    _snap.i2cCount = 0;
    for (uint8_t addr = 0x08; addr < 0x78 && _snap.i2cCount < 8; ++addr) {
        Wire.beginTransmission(addr);
        if (Wire.endTransmission() == 0) {
            _snap.i2cAddrs[_snap.i2cCount++] = addr;
        }
    }
}

void IoController::update() {
    uint32_t now = millis();

    _snap.hallTheta = (digitalRead(Pins::HALL_THETA) == LOW);
    _snap.hallSandR = (digitalRead(Pins::HALL_SAND_R) == LOW);
    _snap.hallPenR  = (digitalRead(Pins::HALL_PEN_R) == LOW);

    bool dockNow = (digitalRead(Pins::SW_DOCK) == LOW);
    if (dockNow != _dockRawLast) {
        _dockRawLast = dockNow;
        _dockEdgeMs = now;
    } else if (now - _dockEdgeMs >= 40) {
        _snap.bridgeDocked = dockNow;
    }

    const int8_t btnPins[3] = {Pins::BTN_HOME, Pins::BTN_RUN, Pins::BTN_MODE};
    for (int i = 0; i < 3; ++i) {
        bool level = (digitalRead(btnPins[i]) == HIGH);
        if (level != _lastBtnState[i] && (now - _btnEdgeMs[i] > 50)) {
            _btnEdgeMs[i] = now;
            _lastBtnState[i] = level;
            if (!level) {
                _pendingEvt = (ButtonEvent)(i + 1);
            }
        }
    }
}

ButtonEvent IoController::pollButtonEvent() {
    ButtonEvent evt = _pendingEvt;
    _pendingEvt = ButtonEvent::NONE;
    return evt;
}
