#include "web_server.h"
#include "config.h"
#include "motion.h"
#include "servo_ctrl.h"
#include "tmc_uart.h"
#include "io_ctrl.h"
#include "led_ctrl.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>

static AsyncWebServer server(80);
static AsyncWebSocket ws("/ws");
WebServerController WebUI;

static File uploadFile;
static bool uploadRejected = false;

static const char* modeName(PlotMode m) {
    return (m == PlotMode::SAND) ? "sand" : "plotter";
}

static const char* stateName(MachineState s) {
    switch (s) {
        case MachineState::IDLE:    return "idle";
        case MachineState::HOMING:  return "homing";
        case MachineState::RUNNING: return "running";
        case MachineState::PAUSED:  return "paused";
        case MachineState::ERROR:   return "error";
    }
    return "idle";
}

String WebServerController::buildStatusJson() {
    JsonDocument doc;
    MotionSnapshot ms = Motion.snapshot();
    IoSnapshot io = HardwareIo.snapshot();
    const TmcStatus& tmc = TmcDrivers.status();

    doc["mode"]             = modeName(ms.mode);
    doc["state"]            = stateName(ms.state);
    doc["homed"]            = ms.homed;
    doc["motorsEnabled"]    = ms.motorsEnabled;
    doc["allowUndocked"]    = ms.allowUndockedPlot;

    doc["thetaRad"]         = ms.thetaRad;
    doc["thetaDeg"]         = ms.thetaRad * 57.2957795;
    doc["rMm"]              = ms.rMm;
    doc["maxRadiusMm"]      = ms.maxRadiusMm;
    doc["feedMmS"]          = ms.feedMmS;
    doc["activeFile"]       = ms.activeFile;
    doc["progress"]         = ms.progress01;
    doc["linesDone"]        = ms.linesDone;
    doc["lastError"]        = ms.lastError;

    doc["servoAngle"]       = ZServo.currentAngle();
    doc["servoPenUp"]       = ZServo.isPenUp();
    doc["servoPower"]       = ZServo.isPowerOn();

    doc["docked"]           = io.bridgeDocked;
    JsonObject halls        = doc["halls"].to<JsonObject>();
    halls["theta"]          = io.hallTheta;
    halls["sandR"]          = io.hallSandR;
    halls["penR"]           = io.hallPenR;

    JsonArray tmcArr        = doc["tmcComms"].to<JsonArray>();
    for (int i = 0; i < 3; ++i) tmcArr.add(tmc.commsOk[i]);
    doc["tmcRunMa"]         = tmc.runMa;
    doc["tmcHoldMa"]        = tmc.holdMa;
    doc["tmcStealth"]       = tmc.stealthChop;

    doc["fsTotalBytes"]     = (uint32_t)LittleFS.totalBytes();
    doc["fsUsedBytes"]      = (uint32_t)LittleFS.usedBytes();

    JsonArray i2cArr        = doc["i2c"].to<JsonArray>();
    for (uint8_t i = 0; i < io.i2cCount; ++i) i2cArr.add(io.i2cAddrs[i]);

    doc["ledMode"]          = (uint8_t)RimLeds.mode();
    doc["ledColor"]         = RimLeds.color();
    doc["ledBrightness"]    = RimLeds.brightness();
    doc["ip"]               = ipAddressString();

    String out;
    serializeJson(doc, out);
    return out;
}

String WebServerController::ipAddressString() const {
    if (WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
    return WiFi.softAPIP().toString();
}

void WebServerController::begin(MachineSettings* cfg) {
    _cfg = cfg;

    WiFi.mode(WIFI_STA);
    bool connected = false;
    if (strlen(_cfg->wifiSsid) > 0) {
        Serial.printf("Connecting to %s...\n", _cfg->wifiSsid);
        WiFi.begin(_cfg->wifiSsid, _cfg->wifiPass);
        uint32_t t0 = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) {
            delay(150);
        }
        connected = (WiFi.status() == WL_CONNECTED);
    }

    if (!connected) {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(Config::AP_SSID, Config::AP_PASS);
        Serial.printf("AP started: %s (%s)\n",
                      Config::AP_SSID, WiFi.softAPIP().toString().c_str());
    } else {
        Serial.printf("Wi-Fi connected: %s\n", WiFi.localIP().toString().c_str());
    }

    if (MDNS.begin(Config::MDNS_HOST)) {
        MDNS.addService("http", "tcp", 80);
    }

    ws.onEvent([](AsyncWebSocket* s, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data, size_t len) {
        if (type == WS_EVT_CONNECT) {
            client->text(WebUI.buildStatusJson());
        }
    });
    server.addHandler(&ws);

    registerRoutes();
    server.begin();
}

void WebServerController::registerRoutes() {
    server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");

    server.on("/api/status", HTTP_GET, [this](AsyncWebServerRequest* req) {
        req->send(200, "application/json", buildStatusJson());
    });

    server.on("/api/jobs", HTTP_GET, [](AsyncWebServerRequest* req) {
        JsonDocument doc;
        JsonArray arr = doc["jobs"].to<JsonArray>();
        File dir = LittleFS.open(Config::JOBS_DIR);
        if (dir && dir.isDirectory()) {
            File f = dir.openNextFile();
            while (f) {
                if (!f.isDirectory()) {
                    JsonObject obj = arr.add<JsonObject>();
                    obj["name"] = String(f.name());
                    obj["size"] = (uint32_t)f.size();
                }
                f = dir.openNextFile();
            }
        }
        String out;
        serializeJson(doc, out);
        req->send(200, "application/json", out);
    });

    server.on("/api/jobs", HTTP_DELETE, [](AsyncWebServerRequest* req) {
        if (Motion.isBusy()) {
            req->send(409, "application/json", "{\"error\":\"Blocked during active motion\"}");
            return;
        }
        if (!req->hasParam("name")) {
            req->send(400, "application/json", "{\"error\":\"Missing name\"}");
            return;
        }
        String name = req->getParam("name")->value();
        String path = name.startsWith("/") ? name : (String(Config::JOBS_DIR) + "/" + name);
        if (LittleFS.exists(path) && LittleFS.remove(path)) {
            req->send(200, "application/json", "{\"ok\":true}");
        } else {
            req->send(404, "application/json", "{\"error\":\"Not found\"}");
        }
    });

    server.on(
        "/api/upload",
        HTTP_POST,
        [](AsyncWebServerRequest* req) {
            if (uploadRejected) {
                req->send(409, "application/json", "{\"error\":\"File upload blocked during active motion\"}");
            } else {
                req->send(200, "application/json", "{\"ok\":true}");
            }
        },
        [](AsyncWebServerRequest* req, String filename, size_t index, uint8_t* data, size_t len, bool final) {
            if (index == 0) {
                uploadRejected = Motion.isBusy();
                if (uploadRejected) return;
                if (!LittleFS.exists(Config::JOBS_DIR)) LittleFS.mkdir(Config::JOBS_DIR);
                int slash = filename.lastIndexOf('/');
                if (slash >= 0) filename = filename.substring(slash + 1);
                String path = String(Config::JOBS_DIR) + "/" + filename;
                uploadFile = LittleFS.open(path, "w");
            }
            if (!uploadRejected && uploadFile && len > 0) {
                uploadFile.write(data, len);
            }
            if (final) {
                if (uploadFile) uploadFile.close();
            }
        }
    );

    server.on("/api/run", HTTP_POST, [](AsyncWebServerRequest* req) {}, nullptr,
        [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                req->send(400, "application/json", "{\"error\":\"Bad JSON\"}");
                return;
            }
            String file = doc["file"] | "";
            if (!file.startsWith("/")) file = String(Config::JOBS_DIR) + "/" + file;
            PlotMode m = (String(doc["mode"] | "sand") == "plotter") ? PlotMode::PLOTTER : PlotMode::SAND;
            float maxR = doc["maxRadius"] | ((m == PlotMode::SAND) ? Config::DEFAULT_SAND_RADIUS_MM : Config::DEFAULT_COASTER_RADIUS_MM);
            float feed = doc["feedMmS"]   | ((m == PlotMode::SAND) ? Config::DEFAULT_SAND_FEED_MMS   : Config::DEFAULT_PLOT_FEED_MMS);
            String err;
            if (Motion.requestRunFile(file, m, maxR, feed, &err)) {
                req->send(200, "application/json", "{\"ok\":true}");
            } else {
                req->send(409, "application/json", "{\"error\":\"" + err + "\"}");
            }
        }
    );

    server.on("/api/erase", HTTP_POST, [](AsyncWebServerRequest* req) {
        bool inward = true;
        if (req->hasParam("inward")) inward = (req->getParam("inward")->value() != "0");
        if (Motion.requestEraseSand(inward)) req->send(200, "application/json", "{\"ok\":true}");
        else req->send(409, "application/json", "{\"error\":\"Busy\"}");
    });

    server.on("/api/pause",  HTTP_POST, [](AsyncWebServerRequest* r) { Motion.pause();  r->send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/resume", HTTP_POST, [](AsyncWebServerRequest* r) { Motion.resume(); r->send(200, "application/json", "{\"ok\":true}"); });
    server.on("/api/stop",   HTTP_POST, [](AsyncWebServerRequest* r) { Motion.stop();   r->send(200, "application/json", "{\"ok\":true}"); });

    server.on("/api/home", HTTP_POST, [](AsyncWebServerRequest* req) {}, nullptr,
        [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
            JsonDocument doc;
            deserializeJson(doc, data, len);
            const char* axis = doc["axis"] | "all";
            if (Motion.requestHome(axis)) req->send(200, "application/json", "{\"ok\":true}");
            else req->send(409, "application/json", "{\"error\":\"Busy\"}");
        }
    );

    server.on("/api/jog", HTTP_POST, [](AsyncWebServerRequest* req) {}, nullptr,
        [](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                req->send(400, "application/json", "{\"error\":\"Bad JSON\"}");
                return;
            }
            if (doc["penUp"] | false) {
                ZServo.penUp();
                req->send(200, "application/json", "{\"ok\":true}");
                return;
            }
            if (doc["penDown"] | false) {
                uint8_t p = doc["pressure"] | 50;
                ZServo.penDown(p);
                req->send(200, "application/json", "{\"ok\":true}");
                return;
            }
            if (!doc["zAngle"].isNull()) {
                ZServo.setRawAngle((int)doc["zAngle"]);
                req->send(200, "application/json", "{\"ok\":true}");
                return;
            }
            double dTh = doc["theta"] | 0.0;
            float dR   = doc["r"]     | 0.0f;
            bool rel   = doc["relative"] | true;
            String err;
            if (Motion.requestJog(dTh, dR, rel, &err)) req->send(200, "application/json", "{\"ok\":true}");
            else req->send(409, "application/json", "{\"error\":\"" + err + "\"}");
        }
    );

    server.on("/api/settings", HTTP_POST, [this](AsyncWebServerRequest* req) {}, nullptr,
        [this](AsyncWebServerRequest* req, uint8_t* data, size_t len, size_t index, size_t total) {
            JsonDocument doc;
            if (deserializeJson(doc, data, len)) {
                req->send(400, "application/json", "{\"error\":\"Bad JSON\"}");
                return;
            }
            if (!doc["mode"].isNull()) {
                PlotMode m = (String(doc["mode"].as<const char*>()) == "plotter") ? PlotMode::PLOTTER : PlotMode::SAND;
                String err;
                if (!Motion.setMode(m, &err)) {
                    req->send(409, "application/json", "{\"error\":\"" + err + "\"}");
                    return;
                }
            }
            if (!doc["allowUndocked"].isNull()) Motion.setAllowUndockedPlot(doc["allowUndocked"].as<bool>());
            if (!doc["motorsEnabled"].isNull()) Motion.setMotorsEnabled(doc["motorsEnabled"].as<bool>());
            if (!doc["feedMmS"].isNull())       Motion.setFeedMmS(doc["feedMmS"].as<float>());
            if (!doc["maxRadiusMm"].isNull())   Motion.setMaxRadiusMm(doc["maxRadiusMm"].as<float>());

            bool saveNvs = false;
            if (!doc["tmcRunMa"].isNull() || !doc["tmcHoldMa"].isNull() || !doc["tmcStealth"].isNull()) {
                _cfg->tmcRunMa       = constrain((int)(doc["tmcRunMa"] | _cfg->tmcRunMa), 250, 1450);
                _cfg->tmcHoldMa      = constrain((int)(doc["tmcHoldMa"] | _cfg->tmcHoldMa), 100, 900);
                _cfg->tmcStealthChop = doc["tmcStealth"] | _cfg->tmcStealthChop;
                TmcDrivers.setCurrentAll(_cfg->tmcRunMa, _cfg->tmcHoldMa, _cfg->tmcStealthChop);
                saveNvs = true;
            }
            if (!doc["servoUpAngle"].isNull() || !doc["servoDownMin"].isNull() || !doc["servoDownMax"].isNull()) {
                _cfg->servoUpAngle = doc["servoUpAngle"] | _cfg->servoUpAngle;
                _cfg->servoDownMin = doc["servoDownMin"] | _cfg->servoDownMin;
                _cfg->servoDownMax = doc["servoDownMax"] | _cfg->servoDownMax;
                ZServo.setCalibration(_cfg->servoUpAngle, _cfg->servoDownMin, _cfg->servoDownMax);
                saveNvs = true;
            }
            if (!doc["ledMode"].isNull())       { _cfg->ledMode = doc["ledMode"].as<uint8_t>(); RimLeds.setMode((LedMode)_cfg->ledMode); saveNvs = true; }
            if (!doc["ledColor"].isNull())      { _cfg->ledColor = doc["ledColor"].as<uint32_t>(); RimLeds.setColor(_cfg->ledColor); saveNvs = true; }
            if (!doc["ledBrightness"].isNull()) { _cfg->ledBrightness = doc["ledBrightness"].as<uint8_t>(); RimLeds.setBrightness(_cfg->ledBrightness); saveNvs = true; }
            if (!doc["wifiSsid"].isNull())      { strlcpy(_cfg->wifiSsid, doc["wifiSsid"].as<const char*>(), sizeof(_cfg->wifiSsid)); saveNvs = true; }
            if (!doc["wifiPass"].isNull())      { strlcpy(_cfg->wifiPass, doc["wifiPass"].as<const char*>(), sizeof(_cfg->wifiPass)); saveNvs = true; }

            if (saveNvs) Store.save(*_cfg);
            req->send(200, "application/json", "{\"ok\":true}");
        }
    );
}

void WebServerController::loop() {
    ws.cleanupClients();
    uint32_t now = millis();
    if (ws.count() > 0 && (now - _lastWsPushMs >= 100)) {
        _lastWsPushMs = now;
        ws.textAll(buildStatusJson());
    }
}
