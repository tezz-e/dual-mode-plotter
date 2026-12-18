#include "servo_ctrl.h"
#include "pins.h"
#include "config.h"

ServoController ZServo;

void ServoController::begin() {
    pinMode(Pins::SERVO_PWR_EN, OUTPUT);
    digitalWrite(Pins::SERVO_PWR_EN, LOW);
    _powerOn = false;

    ledcSetup(Config::SERVO_CH, Config::SERVO_FREQ_HZ, Config::SERVO_RES_BITS);
    ledcAttachPin(Pins::SERVO_PWM, Config::SERVO_CH);

    _upAngle = Config::SERVO_UP_ANGLE_DEF;
    _downMinAngle = Config::SERVO_DOWN_MIN_DEF;
    _downMaxAngle = Config::SERVO_DOWN_MAX_DEF;
    penUp();
}

void ServoController::ensurePowerOn() {
    if (!_powerOn) {
        digitalWrite(Pins::SERVO_PWR_EN, HIGH);
        _powerOn = true;
        delay(20);
    }
    _lastMoveMs = millis();
}

void ServoController::writePwmAngle(int angleDeg) {
    if (angleDeg < 0) angleDeg = 0;
    if (angleDeg > 180) angleDeg = 180;
    uint32_t us = map(angleDeg, 0, 180, Config::SERVO_MIN_US, Config::SERVO_MAX_US);
    uint32_t duty = (us * ((1UL << Config::SERVO_RES_BITS) - 1)) / 20000UL;
    ledcWrite(Config::SERVO_CH, duty);
    _currentAngle = angleDeg;
}

void ServoController::setRawAngle(int angleDeg) {
    ensurePowerOn();
    writePwmAngle(angleDeg);
    _isUp = (angleDeg > ((_upAngle + _downMaxAngle) / 2));
}

void ServoController::penUp() {
    ensurePowerOn();
    writePwmAngle(_upAngle);
    _isUp = true;
}

void ServoController::penDown(uint8_t pressurePct) {
    if (pressurePct > 100) pressurePct = 100;
    ensurePowerOn();
    int target = _downMinAngle + (((_downMaxAngle - _downMinAngle) * (int)pressurePct) / 100);
    writePwmAngle(target);
    _isUp = false;
}

void ServoController::cutPowerNow() {
    ledcWrite(Config::SERVO_CH, 0);
    digitalWrite(Pins::SERVO_PWR_EN, LOW);
    _powerOn = false;
}

void ServoController::setCalibration(int upAngle, int downMinAngle, int downMaxAngle) {
    _upAngle = constrain(upAngle, 0, 180);
    _downMinAngle = constrain(downMinAngle, 0, 180);
    _downMaxAngle = constrain(downMaxAngle, 0, 180);
}

void ServoController::update() {
    if (_powerOn && (millis() - _lastMoveMs >= Config::SERVO_IDLE_CUT_MS)) {
        cutPowerNow();
    }
}
