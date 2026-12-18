#include "led_ctrl.h"
#include "pins.h"
#include "config.h"
#include <Adafruit_NeoPixel.h>

static Adafruit_NeoPixel strip(Config::LED_COUNT, Pins::LED_DATA, NEO_GRB + NEO_KHZ800);
LedController RimLeds;

void LedController::begin() {
    strip.begin();
    strip.setBrightness(_brightness);
    strip.clear();
    strip.show();
}

void LedController::setBrightness(uint8_t b) {
    _brightness = b;
    strip.setBrightness(_brightness);
}

void LedController::update(bool running, float progress01, bool bridgeDocked) {
    uint32_t now = millis();
    if (now - _lastTickMs < 35) return;
    _lastTickMs = now;

    uint8_t r = (_color >> 16) & 0xFF;
    uint8_t g = (_color >> 8)  & 0xFF;
    uint8_t b = _color & 0xFF;

    switch (_mode) {
        case LedMode::OFF:
            strip.clear();
            break;

        case LedMode::SOLID:
            for (uint16_t i = 0; i < strip.numPixels(); ++i) strip.setPixelColor(i, strip.Color(r, g, b));
            break;

        case LedMode::AMBIENT_WARM: {
            uint8_t cr = running ? r : (uint8_t)(r * 0.7f);
            uint8_t cg = running ? g : (uint8_t)(g * 0.7f);
            uint8_t cb = running ? b : (uint8_t)(b * 0.7f);
            for (uint16_t i = 0; i < strip.numPixels(); ++i) strip.setPixelColor(i, strip.Color(cr, cg, cb));
            break;
        }

        case LedMode::BREATHE: {
            float phase = (now % 4000) / 4000.0f * 6.283185f;
            float k = 0.25f + 0.75f * (0.5f - 0.5f * cosf(phase));
            for (uint16_t i = 0; i < strip.numPixels(); ++i) {
                strip.setPixelColor(i, strip.Color((uint8_t)(r * k), (uint8_t)(g * k), (uint8_t)(b * k)));
            }
            break;
        }

        case LedMode::PROGRESS: {
            int lit = (int)(progress01 * strip.numPixels());
            uint32_t activeCol = bridgeDocked ? strip.Color(70, 210, 140) : strip.Color(255, 165, 55);
            for (uint16_t i = 0; i < strip.numPixels(); ++i) {
                strip.setPixelColor(i, (i < lit) ? activeCol : strip.Color(14, 16, 22));
            }
            break;
        }

        case LedMode::RAINBOW: {
            uint16_t shift = (now / 25) & 0xFF;
            for (uint16_t i = 0; i < strip.numPixels(); ++i) {
                uint16_t hue = ((i * 65536UL / strip.numPixels()) + shift * 256UL) & 0xFFFF;
                strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(hue, 220, 255)));
            }
            break;
        }
    }
    strip.show();
}
