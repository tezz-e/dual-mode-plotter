#pragma once
#include <Arduino.h>
#include "settings_store.h"

class WebServerController {
public:
    void begin(MachineSettings* cfg);
    void loop();
    String ipAddressString() const;

private:
    MachineSettings* _cfg = nullptr;
    uint32_t _lastWsPushMs = 0;

    String buildStatusJson();
    void registerRoutes();
};

extern WebServerController WebUI;
