#pragma once
#include <Arduino.h>

enum class LedMode : uint8_t {
    AMBIENT_WARM = 0,
    BREATHE      = 1,
    PROGRESS     = 2,
    RAINBOW      = 3,
    SOLID        = 4,
    OFF          = 5
};

class LedController {
public:
    void begin();
    void update(bool running, float progress01, bool bridgeDocked);

    void setMode(LedMode m) { _mode = m; }
    void setColor(uint32_t rgbHex) { _color = rgbHex; }
    void setBrightness(uint8_t b);

    LedMode  mode() const       { return _mode; }
    uint32_t color() const      { return _color; }
    uint8_t  brightness() const { return _brightness; }

private:
    LedMode  _mode       = LedMode::AMBIENT_WARM;
    uint32_t _color      = 0xFFE6B0;
    uint8_t  _brightness = 90;
    uint32_t _lastTickMs = 0;
};

extern LedController RimLeds;
