#pragma once
#include <Arduino.h>
#include "led_ctrl.h"

struct MachineSettings {
    char     wifiSsid[64]     = "";
    char     wifiPass[64]     = "";

    uint16_t tmcRunMa         = 900;
    uint16_t tmcHoldMa        = 250;
    bool     tmcStealthChop   = true;

    int      servoUpAngle     = 160;
    int      servoDownMin     = 20;
    int      servoDownMax     = 65;

    float    hallThetaOffDeg  = 0.0f;
    float    hallSandROffMm   = -100.0f;
    float    hallPenROffMm    = -105.0f;

    uint8_t  ledMode          = (uint8_t)LedMode::AMBIENT_WARM;
    uint32_t ledColor         = 0xFFE6B0;
    uint8_t  ledBrightness    = 90;
};

class SettingsStore {
public:
    void load(MachineSettings& out);
    void save(const MachineSettings& in);
};

extern SettingsStore Store;
