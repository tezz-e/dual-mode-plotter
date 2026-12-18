#pragma once
#include <Arduino.h>

class ServoController {
public:
    void begin();
    void update();

    void penUp();
    void penDown(uint8_t pressurePct = 50);
    void setRawAngle(int angleDeg);
    void cutPowerNow();

    void setCalibration(int upAngle, int downMinAngle, int downMaxAngle);
    int  upAngle() const      { return _upAngle; }
    int  downMinAngle() const { return _downMinAngle; }
    int  downMaxAngle() const { return _downMaxAngle; }

    int  currentAngle() const { return _currentAngle; }
    bool isPenUp() const      { return _isUp; }
    bool isPowerOn() const    { return _powerOn; }

private:
    int _upAngle      = 160;
    int _downMinAngle = 20;
    int _downMaxAngle = 65;
    int _currentAngle = 160;
    bool _isUp        = true;
    bool _powerOn     = false;
    uint32_t _lastMoveMs = 0;

    void writePwmAngle(int angleDeg);
    void ensurePowerOn();
};

extern ServoController ZServo;
