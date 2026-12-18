#include <Arduino.h>
#include <LittleFS.h>
#include <math.h>
#include "pins.h"
#include "config.h"
#include "settings_store.h"
#include "tmc_uart.h"
#include "servo_ctrl.h"
#include "led_ctrl.h"
#include "io_ctrl.h"
#include "motion.h"
#include "web_server.h"

static MachineSettings cfg;

static void seedDemoTrack() {
    if (!LittleFS.exists(Config::JOBS_DIR)) {
        LittleFS.mkdir(Config::JOBS_DIR);
    }
    const char* demoPath = "/jobs/01_demo_flower.thr";
    if (LittleFS.exists(demoPath)) return;

    File f = LittleFS.open(demoPath, "w");
    if (!f) return;
    f.println("# 5-petal rose demo");
    const int n = 720;
    for (int i = 0; i <= n; ++i) {
        double th = (double)i * (6.28318530718 * 4.0 / n);
        double rho = 0.25 + 0.72 * fabs(sin(2.5 * th));
        f.printf("%.4f %.4f\n", th, rho);
    }
    f.close();
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println("Polar plotter booting...");

    if (!LittleFS.begin(true)) {
        Serial.println("LittleFS mount failed");
    } else {
        seedDemoTrack();
    }

    Store.load(cfg);

    HardwareIo.begin();
    ZServo.begin();
    ZServo.setCalibration(cfg.servoUpAngle, cfg.servoDownMin, cfg.servoDownMax);

    RimLeds.begin();
    RimLeds.setMode((LedMode)cfg.ledMode);
    RimLeds.setColor(cfg.ledColor);
    RimLeds.setBrightness(cfg.ledBrightness);

    TmcDrivers.begin(cfg.tmcRunMa, cfg.tmcHoldMa, cfg.tmcStealthChop);

    Motion.begin();
    Motion.setHallOffsets(cfg.hallThetaOffDeg, cfg.hallSandROffMm, cfg.hallPenROffMm);
    Motion.startTask();

    WebUI.begin(&cfg);
    Serial.printf("Web UI ready: http://%s/ (http://%s.local/)\n",
                  WebUI.ipAddressString().c_str(), Config::MDNS_HOST);
}

void loop() {
    HardwareIo.update();
    ZServo.update();

    MotionSnapshot ms = Motion.snapshot();
    RimLeds.update(ms.state == MachineState::RUNNING, ms.progress01, HardwareIo.isBridgeDocked());

    switch (HardwareIo.pollButtonEvent()) {
        case ButtonEvent::HOME:
            Motion.requestHome("all");
            break;
        case ButtonEvent::RUN_PAUSE:
            if (ms.state == MachineState::RUNNING) {
                Motion.pause();
            } else if (ms.state == MachineState::PAUSED) {
                Motion.resume();
            } else if (ms.state == MachineState::IDLE && ms.mode == PlotMode::SAND) {
                Motion.requestEraseSand(true);
            }
            break;
        case ButtonEvent::MODE_TOGGLE: {
            PlotMode next = (ms.mode == PlotMode::SAND) ? PlotMode::PLOTTER : PlotMode::SAND;
            String err;
            if (!Motion.setMode(next, &err)) {
                Serial.printf("Mode switch blocked: %s\n", err.c_str());
            }
            break;
        }
        default:
            break;
    }

    WebUI.loop();
    delay(5);
}
