#pragma once
#include <stdint.h>

namespace Config {
    constexpr float MOTOR_FULL_STEPS      = 200.0f;
    constexpr int   MICROSTEPS            = 16;
    constexpr float MOTOR_STEPS_PER_REV   = MOTOR_FULL_STEPS * MICROSTEPS;

    // 16T motor pulley to 60T turntable gear (3.75:1)
    constexpr float THETA_GEAR_RATIO      = 60.0f / 16.0f;
    constexpr float THETA_STEPS_PER_REV   = MOTOR_STEPS_PER_REV * THETA_GEAR_RATIO;
    constexpr float THETA_STEPS_PER_DEG   = THETA_STEPS_PER_REV / 360.0f;
    constexpr float THETA_STEPS_PER_RAD   = THETA_STEPS_PER_REV / 6.28318530718f;

    // Coaxial sand radial axis: 20T GT2 central pulley (40 mm/rev) -> 300 steps/mm
    constexpr float SAND_PULLEY_MM_PER_REV = 20.0f * 2.0f;
    constexpr float SAND_R_STEPS_PER_MM    = THETA_STEPS_PER_REV / SAND_PULLEY_MM_PER_REV;

    // Pen radial axis: direct 16T GT2 pulley (32 mm/rev) -> 100 steps/mm
    constexpr float PEN_PULLEY_MM_PER_REV  = 16.0f * 2.0f;
    constexpr float PEN_R_STEPS_PER_MM     = MOTOR_STEPS_PER_REV / PEN_PULLEY_MM_PER_REV;

    constexpr float SAND_R_MIN_MM          = -102.0f;
    constexpr float SAND_R_MAX_MM          = 102.0f;
    constexpr float PEN_R_MIN_MM           = -108.0f;
    constexpr float PEN_R_MAX_MM           = 108.0f;

    constexpr float DEFAULT_SAND_RADIUS_MM    = 100.0f;
    constexpr float DEFAULT_COASTER_RADIUS_MM = 44.0f;

    constexpr float DEFAULT_SAND_FEED_MMS     = 35.0f;
    constexpr float DEFAULT_PLOT_FEED_MMS     = 28.0f;
    constexpr float MAX_THETA_SPEED_SPS       = 12000.0f;
    constexpr float MAX_SAND_R_SPEED_SPS      = 15000.0f;
    constexpr float MAX_PEN_R_SPEED_SPS       = 10000.0f;
    constexpr float DEFAULT_THETA_ACCEL       = 18000.0f;
    constexpr float DEFAULT_R_ACCEL           = 30000.0f;

    constexpr uint16_t DEFAULT_IRUN_MA        = 900;
    constexpr uint16_t DEFAULT_IHOLD_MA       = 250;

    constexpr uint8_t  SERVO_CH               = 0;
    constexpr uint32_t SERVO_FREQ_HZ          = 50;
    constexpr uint8_t  SERVO_RES_BITS         = 14;
    constexpr uint16_t SERVO_MIN_US           = 500;
    constexpr uint16_t SERVO_MAX_US           = 2400;
    constexpr int      SERVO_UP_ANGLE_DEF     = 160;
    constexpr int      SERVO_DOWN_MIN_DEF     = 20;
    constexpr int      SERVO_DOWN_MAX_DEF     = 65;
    constexpr uint32_t SERVO_IDLE_CUT_MS      = 15000UL;

    constexpr uint16_t LED_COUNT              = 32;

    constexpr const char* AP_SSID             = "PolarPlotter-AP";
    constexpr const char* AP_PASS             = "polar1234";
    constexpr const char* MDNS_HOST           = "polarplotter";
    constexpr const char* JOBS_DIR            = "/jobs";
}
