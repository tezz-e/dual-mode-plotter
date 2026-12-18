#include "motion.h"
#include "pins.h"
#include "config.h"
#include "io_ctrl.h"
#include "servo_ctrl.h"
#include <FastAccelStepper.h>
#include <LittleFS.h>
#include <math.h>
#include <string.h>

static FastAccelStepperEngine engine;
static FastAccelStepper* stTheta = nullptr;
static FastAccelStepper* stSandR = nullptr;
static FastAccelStepper* stPenR = nullptr;

MotionPlanner Motion;

static inline int32_t thetaRadToSteps(double rad) {
    return (int32_t)llround(rad * Config::THETA_STEPS_PER_RAD);
}

static inline int32_t sandTargetSteps(int32_t thetaSteps, float rMm) {
    // Coaxial belt: sand sled step count tracks thetaSteps + radial offset
    return thetaSteps + (int32_t)llroundf(rMm * Config::SAND_R_STEPS_PER_MM);
}

static inline int32_t penTargetSteps(float rMm) {
    return (int32_t)llroundf(rMm * Config::PEN_R_STEPS_PER_MM);
}

void MotionPlanner::begin() {
    _mutex = xSemaphoreCreateMutex();
    pinMode(Pins::DRV_ENN, OUTPUT);
    digitalWrite(Pins::DRV_ENN, HIGH);

    engine.init();

    stTheta = engine.stepperConnectToPin(Pins::M1_THETA_STEP);
    if (stTheta) {
        stTheta->setDirectionPin(Pins::M1_THETA_DIR);
        stTheta->setAcceleration((int32_t)Config::DEFAULT_THETA_ACCEL);
        stTheta->setSpeedInHz(3200);
    }

    stSandR = engine.stepperConnectToPin(Pins::M2_SAND_R_STEP);
    if (stSandR) {
        stSandR->setDirectionPin(Pins::M2_SAND_R_DIR);
        stSandR->setAcceleration((int32_t)Config::DEFAULT_R_ACCEL);
        stSandR->setSpeedInHz(6000);
    }

    stPenR = engine.stepperConnectToPin(Pins::M3_PEN_R_STEP);
    if (stPenR) {
        stPenR->setDirectionPin(Pins::M3_PEN_R_DIR);
        stPenR->setAcceleration((int32_t)Config::DEFAULT_R_ACCEL);
        stPenR->setSpeedInHz(3200);
    }
}

void MotionPlanner::startTask() {
    xTaskCreatePinnedToCore(taskTrampoline, "motion_task", 8192, this, 4, nullptr, 1);
}

void MotionPlanner::taskTrampoline(void* arg) {
    static_cast<MotionPlanner*>(arg)->taskLoop();
}

void MotionPlanner::setState(MachineState st, const char* err) {
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.state = st;
    if (err) _snap.lastError = err;
    xSemaphoreGive(_mutex);
}

void MotionPlanner::setMotorsEnabled(bool en) {
    digitalWrite(Pins::DRV_ENN, en ? LOW : HIGH);
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.motorsEnabled = en;
    xSemaphoreGive(_mutex);
}

void MotionPlanner::setFeedMmS(float feedMmS) {
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.feedMmS = constrain(feedMmS, 2.0f, 80.0f);
    xSemaphoreGive(_mutex);
}

void MotionPlanner::setMaxRadiusMm(float rMm) {
    xSemaphoreTake(_mutex, portMAX_DELAY);
    float lim = (_snap.mode == PlotMode::SAND) ? Config::SAND_R_MAX_MM : Config::PEN_R_MAX_MM;
    _snap.maxRadiusMm = constrain(rMm, 10.0f, lim);
    xSemaphoreGive(_mutex);
}

void MotionPlanner::setHallOffsets(float thetaDeg, float sandRMm, float penRMm) {
    _thetaHallOffsetDeg = thetaDeg;
    _sandRHallOffsetMm = sandRMm;
    _penRHallOffsetMm = penRMm;
}

bool MotionPlanner::setMode(PlotMode m, String* errOut) {
    if (isBusy()) {
        if (errOut) *errOut = "Cannot switch mode while moving";
        return false;
    }
    if (m == PlotMode::PLOTTER && !HardwareIo.isBridgeDocked() && !_snap.allowUndockedPlot) {
        if (errOut) *errOut = "Pen bridge not docked";
        return false;
    }
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.mode = m;
    _snap.maxRadiusMm = (m == PlotMode::SAND) ? Config::DEFAULT_SAND_RADIUS_MM : Config::DEFAULT_COASTER_RADIUS_MM;
    _snap.feedMmS = (m == PlotMode::SAND) ? Config::DEFAULT_SAND_FEED_MMS : Config::DEFAULT_PLOT_FEED_MMS;
    _snap.lastError = "";
    xSemaphoreGive(_mutex);
    if (m == PlotMode::PLOTTER) ZServo.penUp();
    return true;
}

MotionSnapshot MotionPlanner::snapshot() const {
    xSemaphoreTake(_mutex, portMAX_DELAY);
    MotionSnapshot copy = _snap;
    xSemaphoreGive(_mutex);
    return copy;
}

bool MotionPlanner::isBusy() const {
    xSemaphoreTake(_mutex, portMAX_DELAY);
    MachineState st = _snap.state;
    xSemaphoreGive(_mutex);
    return (st == MachineState::HOMING || st == MachineState::RUNNING || st == MachineState::PAUSED);
}

void MotionPlanner::updateLiveCoords() {
    if (!stTheta) return;
    int32_t s1 = stTheta->getCurrentPosition();
    double th = (double)s1 / Config::THETA_STEPS_PER_RAD;
    float r = 0.0f;
    if (_snap.mode == PlotMode::SAND && stSandR) {
        r = (float)(stSandR->getCurrentPosition() - s1) / Config::SAND_R_STEPS_PER_MM;
    } else if (_snap.mode == PlotMode::PLOTTER && stPenR) {
        r = (float)stPenR->getCurrentPosition() / Config::PEN_R_STEPS_PER_MM;
    }
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.thetaRad = th;
    _snap.rMm = r;
    xSemaphoreGive(_mutex);
}

void MotionPlanner::waitSteppersIdle() {
    while ((stTheta && stTheta->isRunning()) ||
           (stSandR && stSandR->isRunning()) ||
           (stPenR  && stPenR->isRunning())) {
        if (_stopReq) {
            if (stTheta) stTheta->forceStopAndNewPosition(stTheta->getCurrentPosition());
            if (stSandR) stSandR->forceStopAndNewPosition(stSandR->getCurrentPosition());
            if (stPenR)  stPenR->forceStopAndNewPosition(stPenR->getCurrentPosition());
            break;
        }
        updateLiveCoords();
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    updateLiveCoords();
}

bool MotionPlanner::movePolarSync(double targetThetaRad, float targetRMm, float feedMmS) {
    if (!stTheta) return false;
    while (_pauseReq && !_stopReq) {
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (_stopReq) return false;

    PlotMode mode = _snap.mode;
    bool isSand = (mode == PlotMode::SAND);
    targetRMm = isSand
        ? constrain(targetRMm, Config::SAND_R_MIN_MM, Config::SAND_R_MAX_MM)
        : constrain(targetRMm, Config::PEN_R_MIN_MM, Config::PEN_R_MAX_MM);

    FastAccelStepper* stRad = isSand ? stSandR : stPenR;
    if (!stRad) return false;

    int32_t curS1 = stTheta->getCurrentPosition();
    int32_t tgtS1 = thetaRadToSteps(targetThetaRad);
    int32_t curSR = stRad->getCurrentPosition();
    int32_t tgtSR = isSand ? sandTargetSteps(tgtS1, targetRMm) : penTargetSteps(targetRMm);

    int32_t ds1 = abs(tgtS1 - curS1);
    int32_t dsR = abs(tgtSR - curSR);
    if (ds1 == 0 && dsR == 0) return true;

    double curThetaRad = (double)curS1 / Config::THETA_STEPS_PER_RAD;
    float curR = isSand
        ? ((float)(curSR - curS1) / Config::SAND_R_STEPS_PER_MM)
        : ((float)curSR / Config::PEN_R_STEPS_PER_MM);

    float avgR = max(4.0f, 0.5f * (fabsf(curR) + fabsf(targetRMm)));
    double dTh = fabs(targetThetaRad - curThetaRad);
    float dR = fabsf(targetRMm - curR);
    float arcMm = max(0.02f, (float)sqrt((avgR * dTh) * (avgR * dTh) + dR * dR));
    float dt = max(0.002f, arcMm / max(feedMmS, 2.0f));

    float v1 = ds1 / dt;
    float vR = dsR / dt;
    float maxRadSps = isSand ? Config::MAX_SAND_R_SPEED_SPS : Config::MAX_PEN_R_SPEED_SPS;
    float scale = 1.0f;
    if (v1 > Config::MAX_THETA_SPEED_SPS) scale = min(scale, Config::MAX_THETA_SPEED_SPS / v1);
    if (vR > maxRadSps)                   scale = min(scale, maxRadSps / vR);

    stTheta->setSpeedInHz((uint32_t)max(20.0f, v1 * scale));
    stRad->setSpeedInHz((uint32_t)max(20.0f, vR * scale));
    stTheta->setAcceleration((int32_t)Config::DEFAULT_THETA_ACCEL);
    stRad->setAcceleration((int32_t)Config::DEFAULT_R_ACCEL);
    stTheta->moveTo(tgtS1);
    stRad->moveTo(tgtSR);

    waitSteppersIdle();
    return !_stopReq;
}

bool MotionPlanner::requestHome(const char* axis) {
    if (isBusy()) return false;
    _stopReq = false;
    _pauseReq = false;
    if (strcmp(axis, "theta") == 0)       _cmd = PendingCmd::HOME_THETA;
    else if (strcmp(axis, "sand_r") == 0) _cmd = PendingCmd::HOME_SAND_R;
    else if (strcmp(axis, "pen_r") == 0)  _cmd = PendingCmd::HOME_PEN_R;
    else                                  _cmd = PendingCmd::HOME_ALL;
    return true;
}

bool MotionPlanner::requestRunFile(const String& path, PlotMode mode, float maxRadiusMm, float feedMmS, String* errOut) {
    if (isBusy()) {
        if (errOut) *errOut = "Plotter busy";
        return false;
    }
    if (!LittleFS.exists(path)) {
        if (errOut) *errOut = "Job file not found";
        return false;
    }
    if (mode == PlotMode::PLOTTER && !HardwareIo.isBridgeDocked() && !_snap.allowUndockedPlot) {
        if (errOut) *errOut = "Pen bridge not docked";
        return false;
    }
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.mode = mode;
    _snap.maxRadiusMm = maxRadiusMm;
    _snap.feedMmS = feedMmS;
    _snap.activeFile = path;
    _snap.lastError = "";
    _snap.progress01 = 0.0f;
    _snap.linesDone = 0;
    _snap.bytesDone = 0;
    strlcpy(_pendingFile, path.c_str(), sizeof(_pendingFile));
    xSemaphoreGive(_mutex);
    _stopReq = false;
    _pauseReq = false;
    _cmd = PendingCmd::RUN_FILE;
    return true;
}

bool MotionPlanner::requestEraseSand(bool inward) {
    if (isBusy()) return false;
    _stopReq = false;
    _pauseReq = false;
    _eraseInward = inward;
    _cmd = PendingCmd::ERASE_SAND;
    return true;
}

bool MotionPlanner::requestJog(double dThetaDeg, float dRMm, bool relative, String* errOut) {
    if (isBusy()) {
        if (errOut) *errOut = "Plotter busy";
        return false;
    }
    if (_snap.mode == PlotMode::PLOTTER && !HardwareIo.isBridgeDocked() && !_snap.allowUndockedPlot) {
        if (errOut) *errOut = "Pen bridge not docked";
        return false;
    }
    _stopReq = false;
    _pauseReq = false;
    _jogThetaDeg = dThetaDeg;
    _jogRMm = dRMm;
    _jogRel = relative;
    _cmd = PendingCmd::JOG;
    return true;
}

void MotionPlanner::pause() {
    if (_snap.state == MachineState::RUNNING) {
        _pauseReq = true;
        setState(MachineState::PAUSED);
    }
}

void MotionPlanner::resume() {
    if (_snap.state == MachineState::PAUSED) {
        _pauseReq = false;
        setState(MachineState::RUNNING);
    }
}

void MotionPlanner::stop() {
    _stopReq = true;
    _pauseReq = false;
    if (stTheta) stTheta->forceStopAndNewPosition(stTheta->getCurrentPosition());
    if (stSandR) stSandR->forceStopAndNewPosition(stSandR->getCurrentPosition());
    if (stPenR)  stPenR->forceStopAndNewPosition(stPenR->getCurrentPosition());
    ZServo.penUp();
}

void MotionPlanner::taskLoop() {
    for (;;) {
        PendingCmd c = _cmd;
        if (c != PendingCmd::NONE) {
            _cmd = PendingCmd::NONE;
            switch (c) {
                case PendingCmd::HOME_ALL:    executeHomeAll();   break;
                case PendingCmd::HOME_THETA:  executeHomeTheta(); break;
                case PendingCmd::HOME_SAND_R: executeHomeSandR(); break;
                case PendingCmd::HOME_PEN_R:  executeHomePenR();  break;
                case PendingCmd::RUN_FILE:    executeJobFile();   break;
                case PendingCmd::ERASE_SAND:  executeEraseSand(); break;
                case PendingCmd::JOG:         executeJog();       break;
                default: break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

bool MotionPlanner::executeHomeTheta() {
    if (!stTheta) return false;
    setMotorsEnabled(true);
    setState(MachineState::HOMING);

    if (HardwareIo.isHallTheta()) {
        stTheta->setSpeedInHz(2000);
        stTheta->setAcceleration(12000);
        stTheta->move((int32_t)(30.0f * Config::THETA_STEPS_PER_DEG));
        while (stTheta->isRunning() && !_stopReq) vTaskDelay(pdMS_TO_TICKS(5));
    }

    stTheta->setSpeedInHz(2600);
    stTheta->setAcceleration(12000);
    stTheta->move((int32_t)(400.0f * Config::THETA_STEPS_PER_DEG));
    while (stTheta->isRunning() && !HardwareIo.isHallTheta() && !_stopReq) {
        if (stSandR) {
            // Keep sand_r tracking theta so the sled stays stationary during theta homing
            stSandR->setSpeedInHz(3000);
            stSandR->moveTo(stTheta->getCurrentPosition());
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    stTheta->forceStopAndNewPosition(0);
    if (stSandR) stSandR->forceStopAndNewPosition(0);

    bool ok = HardwareIo.isHallTheta() && !_stopReq;
    if (ok && fabsf(_thetaHallOffsetDeg) > 0.01f) {
        int32_t offSteps = (int32_t)llroundf(_thetaHallOffsetDeg * Config::THETA_STEPS_PER_DEG);
        stTheta->setSpeedInHz(2400);
        stTheta->moveTo(offSteps);
        if (stSandR) { stSandR->setSpeedInHz(2400); stSandR->moveTo(offSteps); }
        waitSteppersIdle();
        stTheta->setCurrentPosition(0);
        if (stSandR) stSandR->setCurrentPosition(0);
    }

    setState(ok ? MachineState::IDLE : MachineState::ERROR, (!ok && !_stopReq) ? "Theta homing timeout" : nullptr);
    updateLiveCoords();
    return ok;
}

bool MotionPlanner::executeHomeSandR() {
    if (!stSandR || !stTheta) return false;
    setMotorsEnabled(true);
    setState(MachineState::HOMING);

    int32_t baseTheta = stTheta->getCurrentPosition();
    if (HardwareIo.isHallSandR()) {
        stSandR->setSpeedInHz(3600);
        stSandR->setAcceleration(20000);
        stSandR->move((int32_t)(12.0f * Config::SAND_R_STEPS_PER_MM));
        while (stSandR->isRunning() && !_stopReq) vTaskDelay(pdMS_TO_TICKS(5));
    }

    stSandR->setSpeedInHz(4500);
    stSandR->setAcceleration(20000);
    stSandR->move(-(int32_t)(220.0f * Config::SAND_R_STEPS_PER_MM));
    while (stSandR->isRunning() && !HardwareIo.isHallSandR() && !_stopReq) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    stSandR->forceStopAndNewPosition(baseTheta);
    bool ok = HardwareIo.isHallSandR() && !_stopReq;

    if (ok) {
        int32_t zeroDelta = (int32_t)llroundf(-_sandRHallOffsetMm * Config::SAND_R_STEPS_PER_MM);
        stSandR->setSpeedInHz(5000);
        stSandR->moveTo(baseTheta + zeroDelta);
        waitSteppersIdle();
        stSandR->setCurrentPosition(baseTheta);
    }

    setState(ok ? MachineState::IDLE : MachineState::ERROR, (!ok && !_stopReq) ? "Sand-r homing timeout" : nullptr);
    updateLiveCoords();
    return ok;
}

bool MotionPlanner::executeHomePenR() {
    if (!stPenR) return false;
    if (!HardwareIo.isBridgeDocked() && !_snap.allowUndockedPlot) {
        setState(MachineState::ERROR, "Pen bridge not docked");
        return false;
    }
    ZServo.penUp();
    delay(250);
    setMotorsEnabled(true);
    setState(MachineState::HOMING);

    if (HardwareIo.isHallPenR()) {
        stPenR->setSpeedInHz(1600);
        stPenR->setAcceleration(15000);
        stPenR->move((int32_t)(10.0f * Config::PEN_R_STEPS_PER_MM));
        while (stPenR->isRunning() && !_stopReq) vTaskDelay(pdMS_TO_TICKS(5));
    }

    stPenR->setSpeedInHz(2000);
    stPenR->setAcceleration(15000);
    stPenR->move(-(int32_t)(240.0f * Config::PEN_R_STEPS_PER_MM));
    while (stPenR->isRunning() && !HardwareIo.isHallPenR() && !_stopReq) {
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    stPenR->forceStopAndNewPosition(0);
    bool ok = HardwareIo.isHallPenR() && !_stopReq;

    if (ok) {
        stPenR->setSpeedInHz(2400);
        stPenR->moveTo((int32_t)llroundf(-_penRHallOffsetMm * Config::PEN_R_STEPS_PER_MM));
        waitSteppersIdle();
        stPenR->setCurrentPosition(0);
    }

    setState(ok ? MachineState::IDLE : MachineState::ERROR, (!ok && !_stopReq) ? "Pen-r homing timeout" : nullptr);
    updateLiveCoords();
    return ok;
}

void MotionPlanner::executeHomeAll() {
    if (HardwareIo.isBridgeDocked()) ZServo.penUp();
    bool ok1 = executeHomeTheta();
    bool ok2 = ok1 ? executeHomeSandR() : false;
    bool ok3 = (ok2 && HardwareIo.isBridgeDocked()) ? executeHomePenR() : true;
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.homed = ok1 && ok2 && ok3;
    _snap.state = _snap.homed ? MachineState::IDLE : MachineState::ERROR;
    xSemaphoreGive(_mutex);
}

void MotionPlanner::executeJog() {
    setMotorsEnabled(true);
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.state = MachineState::RUNNING;
    double curTh = _snap.thetaRad;
    float curR = _snap.rMm;
    float feed = _snap.feedMmS;
    xSemaphoreGive(_mutex);

    double tgtRad = _jogRel ? (curTh + _jogThetaDeg * (M_PI / 180.0)) : (_jogThetaDeg * (M_PI / 180.0));
    float tgtR = _jogRel ? (curR + _jogRMm) : _jogRMm;
    movePolarSync(tgtRad, tgtR, feed);

    setState(MachineState::IDLE);
}

void MotionPlanner::executeEraseSand() {
    setMotorsEnabled(true);
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.mode = PlotMode::SAND;
    _snap.state = MachineState::RUNNING;
    _snap.activeFile = "Erase Spiral";
    _snap.progress01 = 0.0f;
    float rMax = constrain(_snap.maxRadiusMm, 20.0f, Config::SAND_R_MAX_MM);
    float feed = _snap.feedMmS;
    xSemaphoreGive(_mutex);

    const float pitchMm = 4.5f;
    const int loops = (int)ceilf(rMax / pitchMm);
    const int ptsPerRev = 72;
    const int totalPts = loops * ptsPerRev;

    double baseTh = _snap.thetaRad;
    for (int i = 0; i <= totalPts && !_stopReq; ++i) {
        float t = (float)i / (float)totalPts;
        float r = _eraseInward ? (rMax * (1.0f - t)) : (rMax * t);
        double th = baseTh + (double)i * (2.0 * M_PI / ptsPerRev);
        if (!movePolarSync(th, r, feed)) break;
        xSemaphoreTake(_mutex, portMAX_DELAY);
        _snap.progress01 = t;
        xSemaphoreGive(_mutex);
    }

    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.state = MachineState::IDLE;
    _snap.activeFile = "";
    _snap.progress01 = 1.0f;
    xSemaphoreGive(_mutex);
}

void MotionPlanner::executeJobFile() {
    File f = LittleFS.open(_pendingFile, "r");
    if (!f) {
        setState(MachineState::ERROR, "Failed to open job file");
        return;
    }

    uint32_t fsize = f.size();
    setMotorsEnabled(true);
    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.state = MachineState::RUNNING;
    _snap.fileBytes = fsize;
    _snap.bytesDone = 0;
    _snap.linesDone = 0;
    _snap.progress01 = 0.0f;
    float maxR = _snap.maxRadiusMm;
    float feed = _snap.feedMmS;
    bool isPlot = (_snap.mode == PlotMode::PLOTTER);
    xSemaphoreGive(_mutex);

    if (isPlot) ZServo.penUp();

    char line[128];
    double prevTh = _snap.thetaRad;
    float prevR = _snap.rMm;
    bool firstPt = true;

    while (f.available() && !_stopReq) {
        while (_pauseReq && !_stopReq) vTaskDelay(pdMS_TO_TICKS(25));
        if (_stopReq) break;

        size_t len = f.readBytesUntil('\n', line, sizeof(line) - 1);
        line[len] = '\0';
        char* p = line;
        while (*p == ' ' || *p == '\t' || *p == '\r') ++p;
        if (*p == '\0') continue;

        if (*p == '#') {
            if (isPlot) {
                if (strstr(p, "PEN UP") != nullptr) {
                    ZServo.penUp();
                    vTaskDelay(pdMS_TO_TICKS(140));
                } else if (strstr(p, "PEN DOWN") != nullptr) {
                    int pct = 50;
                    const char* dn = strstr(p, "PEN DOWN");
                    if (dn && strlen(dn) > 9) {
                        int val = atoi(dn + 9);
                        if (val >= 0 && val <= 100) pct = val;
                    }
                    ZServo.penDown((uint8_t)pct);
                    vTaskDelay(pdMS_TO_TICKS(150));
                }
            }
            continue;
        }

        char* endPtr = nullptr;
        double th = strtod(p, &endPtr);
        if (endPtr == p) continue;
        float rho = strtof(endPtr, &endPtr);
        float tgtR = rho * maxR;

        if (firstPt) {
            if (!movePolarSync(th, tgtR, feed)) break;
            firstPt = false;
        } else {
            double dTh = th - prevTh;
            float dR = tgtR - prevR;
            float avgR = max(5.0f, 0.5f * (fabsf(prevR) + fabsf(tgtR)));
            float chord = (float)sqrt((avgR * dTh) * (avgR * dTh) + dR * dR);
            int sub = (chord > 1.2f) ? min(64, (int)ceilf(chord / 1.0f)) : 1;
            for (int k = 1; k <= sub && !_stopReq; ++k) {
                float u = (float)k / (float)sub;
                if (!movePolarSync(prevTh + dTh * u, prevR + dR * u, _snap.feedMmS)) break;
            }
        }
        prevTh = th;
        prevR = tgtR;

        uint32_t pos = f.position();
        xSemaphoreTake(_mutex, portMAX_DELAY);
        _snap.bytesDone = pos;
        _snap.linesDone += 1;
        _snap.progress01 = (fsize > 0) ? ((float)pos / (float)fsize) : 1.0f;
        xSemaphoreGive(_mutex);
    }

    f.close();
    if (isPlot) ZServo.penUp();

    xSemaphoreTake(_mutex, portMAX_DELAY);
    _snap.state = MachineState::IDLE;
    _snap.progress01 = _stopReq ? _snap.progress01 : 1.0f;
    _snap.activeFile = "";
    xSemaphoreGive(_mutex);
}
