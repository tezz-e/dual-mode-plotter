#include "settings_store.h"
#include "config.h"
#include <Preferences.h>

SettingsStore Store;
static Preferences prefs;

void SettingsStore::load(MachineSettings& out) {
    prefs.begin("polarplot", true);
    strlcpy(out.wifiSsid, prefs.getString("ssid", "").c_str(), sizeof(out.wifiSsid));
    strlcpy(out.wifiPass, prefs.getString("pass", "").c_str(), sizeof(out.wifiPass));

    out.tmcRunMa       = prefs.getUShort("runMa", Config::DEFAULT_IRUN_MA);
    out.tmcHoldMa      = prefs.getUShort("holdMa", Config::DEFAULT_IHOLD_MA);
    out.tmcStealthChop = prefs.getBool("stealth", true);

    out.servoUpAngle   = prefs.getInt("srvUp", Config::SERVO_UP_ANGLE_DEF);
    out.servoDownMin   = prefs.getInt("srvMin", Config::SERVO_DOWN_MIN_DEF);
    out.servoDownMax   = prefs.getInt("srvMax", Config::SERVO_DOWN_MAX_DEF);

    out.hallThetaOffDeg = prefs.getFloat("offTh", 0.0f);
    out.hallSandROffMm  = prefs.getFloat("offSr", -100.0f);
    out.hallPenROffMm   = prefs.getFloat("offPr", -105.0f);

    out.ledMode       = prefs.getUChar("ledM", (uint8_t)LedMode::AMBIENT_WARM);
    out.ledColor      = prefs.getULong("ledC", 0xFFE6B0);
    out.ledBrightness = prefs.getUChar("ledB", 90);
    prefs.end();
}

void SettingsStore::save(const MachineSettings& in) {
    prefs.begin("polarplot", false);
    prefs.putString("ssid", in.wifiSsid);
    prefs.putString("pass", in.wifiPass);

    prefs.putUShort("runMa", in.tmcRunMa);
    prefs.putUShort("holdMa", in.tmcHoldMa);
    prefs.putBool("stealth", in.tmcStealthChop);

    prefs.putInt("srvUp", in.servoUpAngle);
    prefs.putInt("srvMin", in.servoDownMin);
    prefs.putInt("srvMax", in.servoDownMax);

    prefs.putFloat("offTh", in.hallThetaOffDeg);
    prefs.putFloat("offSr", in.hallSandROffMm);
    prefs.putFloat("offPr", in.hallPenROffMm);

    prefs.putUChar("ledM", in.ledMode);
    prefs.putULong("ledC", in.ledColor);
    prefs.putUChar("ledB", in.ledBrightness);
    prefs.end();
}
