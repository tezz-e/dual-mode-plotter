#pragma once
#include <Arduino.h>
#include "pins.h"

enum class ButtonEvent : uint8_t {
    NONE = 0,
    HOME = 1,
    RUN_PAUSE = 2,
    MODE_TOGGLE = 3
};

struct IoSnapshot {
    bool hallTheta   = false;
    bool hallSandR   = false;
    bool hallPenR    = false;
    bool bridgeDocked = false;
    uint8_t i2cCount = 0;
    uint8_t i2cAddrs[8] = {0};
};

class IoController {
public:
    void begin();
    void update();
    ButtonEvent pollButtonEvent();
    const IoSnapshot& snapshot() const { return _snap; }

    bool isHallTheta() const   { return digitalRead(Pins::HALL_THETA) == LOW; }
    bool isHallSandR() const   { return digitalRead(Pins::HALL_SAND_R) == LOW; }
    bool isHallPenR() const    { return digitalRead(Pins::HALL_PEN_R) == LOW; }
    bool isBridgeDocked() const { return _snap.bridgeDocked; }

    void scanI2C();

private:
    IoSnapshot _snap;
    bool _lastBtnState[3]   = {true, true, true};
    uint32_t _btnEdgeMs[3]  = {0, 0, 0};
    ButtonEvent _pendingEvt = ButtonEvent::NONE;
    uint32_t _dockEdgeMs    = 0;
    bool _dockRawLast       = true;
};

extern IoController HardwareIo;
