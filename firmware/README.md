# Dual-Mode Polar Plotter Firmware

PlatformIO firmware for the `ESP32-S3-DevKitC-1` (`N8R16`) carrier board ([PCB_PINOUT.md](../pcb/PCB_PINOUT.md)).

## Overview
- Uses `FastAccelStepper` on Core 1 for polar motion (`theta`, coaxial `sand_r`, and `pen_r`), Hall homing, and `.thr` playback from LittleFS.
- Uses `TMCStepper` over single-wire `Serial1` UART for `TMC2208` current/microstep setup (`StealthChop` by default).
- Hosts a LittleFS web UI + `/ws` WebSocket status stream on Core 0 (`PolarPlotter-AP` / `polarplotter.local`).
- Controls the `MG90S` pen-lift cam over LEDC PWM with a 15 s idle 5V gate shutoff, `WS2812B` rim LEDs, and physical `Home`, `Run/Pause`, and `Mode` buttons.

## Build & Flash
```bash
pio run
pio run -t buildfs
pio run -t upload
pio run -t uploadfs
```
