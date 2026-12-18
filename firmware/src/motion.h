#pragma once
#include <Arduino.h>

enum class PlotMode : uint8_t {
    SAND    = 0,
    PLOTTER = 1
};

enum class MachineState : uint8_t {
    IDLE    = 0,
    HOMING  = 1,
    RUNNING = 2,
    PAUSED  = 3,
    ERROR   = 4
};

struct MotionSnapshot {
    PlotMode mode = PlotMode::SAND;
    MachineState state = MachineState::IDLE;
    bool homed = false;
    bool motorsEnabled = false;
    bool allowUndockedPlot = false;

    double thetaRad = 0.0;
    float rMm = 0.0f;
    float maxRadiusMm = 100.0f;
    float feedMmS = 35.0f;

    String activeFile = "";
    String lastError = "";
    uint32_t fileBytes = 0;
    uint32_t bytesDone = 0;
    uint32_t linesDone = 0;
    float progress01 = 0.0f;
};

class MotionPlanner {
public:
    void begin();
    void startTask();

    bool setMode(PlotMode m, String* errOut = nullptr);
    void setAllowUndockedPlot(bool allow) { _snap.allowUndockedPlot = allow; }
    void setMotorsEnabled(bool en);
    void setFeedMmS(float feedMmS);
    void setMaxRadiusMm(float rMm);
    void setHallOffsets(float thetaDeg, float sandRMm, float penRMm);

    bool requestHome(const char* axis = "all");
    bool requestRunFile(const String& path, PlotMode mode, float maxRadiusMm, float feedMmS, String* errOut = nullptr);
    bool requestEraseSand(bool inward = true);
    bool requestJog(double dThetaDeg, float dRMm, bool relative, String* errOut = nullptr);
    void pause();
    void resume();
    void stop();

    MotionSnapshot snapshot() const;
    bool isBusy() const;

private:
    volatile bool _stopReq = false;
    volatile bool _pauseReq = false;

    enum class PendingCmd : uint8_t {
        NONE = 0, HOME_ALL, HOME_THETA, HOME_SAND_R, HOME_PEN_R, RUN_FILE, ERASE_SAND, JOG
    };
    volatile PendingCmd _cmd = PendingCmd::NONE;
    SemaphoreHandle_t _mutex = nullptr;

    MotionSnapshot _snap;
    char _pendingFile[96] = {0};
    double _jogThetaDeg = 0.0;
    float _jogRMm = 0.0f;
    bool _jogRel = true;
    bool _eraseInward = true;

    float _thetaHallOffsetDeg = 0.0f;
    float _sandRHallOffsetMm = -100.0f;
    float _penRHallOffsetMm = -105.0f;

    static void taskTrampoline(void* arg);
    void taskLoop();
    void setState(MachineState st, const char* err = nullptr);

    void executeHomeAll();
    bool executeHomeTheta();
    bool executeHomeSandR();
    bool executeHomePenR();
    void executeJobFile();
    void executeEraseSand();
    void executeJog();

    bool movePolarSync(double targetThetaRad, float targetRMm, float feedMmS);
    void waitSteppersIdle();
    void updateLiveCoords();
};

extern MotionPlanner Motion;
