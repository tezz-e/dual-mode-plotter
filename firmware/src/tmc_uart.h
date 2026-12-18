#pragma once
#include <Arduino.h>

enum class MotorId : uint8_t {
    THETA  = 0,
    SAND_R = 1,
    PEN_R  = 2
};

struct TmcStatus {
    bool initialized[3] = {false, false, false};
    bool commsOk[3]     = {false, false, false};
    uint16_t runMa      = 900;
    uint16_t holdMa     = 250;
    bool stealthChop    = true;
};

class TmcUartManager {
public:
    void begin(uint16_t runMa, uint16_t holdMa, bool stealthChop = true);
    bool configureDriver(MotorId id, uint16_t runMa, uint16_t holdMa, bool stealthChop = true);
    void setCurrentAll(uint16_t runMa, uint16_t holdMa, bool stealthChop);
    bool probeDriver(MotorId id);
    const TmcStatus& status() const { return _status; }

private:
    TmcStatus _status;
    int8_t pinFor(MotorId id) const;
};

extern TmcUartManager TmcDrivers;
