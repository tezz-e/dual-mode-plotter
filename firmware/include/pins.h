#pragma once
#include <stdint.h>

namespace Pins {
    // Steppers (TMC2208)
    constexpr int8_t M1_THETA_STEP  = 4;
    constexpr int8_t M1_THETA_DIR   = 5;
    constexpr int8_t M1_THETA_UART  = 6;

    constexpr int8_t M2_SAND_R_STEP = 15;
    constexpr int8_t M2_SAND_R_DIR  = 16;
    constexpr int8_t M2_SAND_R_UART = 17;

    constexpr int8_t M3_PEN_R_STEP  = 18;
    constexpr int8_t M3_PEN_R_DIR   = 8;
    constexpr int8_t M3_PEN_R_UART  = 9;

    constexpr int8_t DRV_ENN        = 7;

    // Pen servo + 5V high-side switch
    constexpr int8_t SERVO_PWM      = 10;
    constexpr int8_t SERVO_PWR_EN   = 11;

    constexpr int8_t LED_DATA       = 12;

    // Hall sensors & dock microswitch
    constexpr int8_t HALL_THETA     = 13;
    constexpr int8_t HALL_SAND_R    = 14;
    constexpr int8_t HALL_PEN_R     = 1;
    constexpr int8_t SW_DOCK        = 2;

    // Rear tactile buttons
    constexpr int8_t BTN_HOME       = 42;
    constexpr int8_t BTN_RUN        = 41;
    constexpr int8_t BTN_MODE       = 40;

    // Spare I2C
    constexpr int8_t I2C_SDA        = 21;
    constexpr int8_t I2C_SCL        = 47;
}
