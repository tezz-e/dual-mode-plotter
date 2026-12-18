# Dual-Mode Polar Plotter

Desktop polar plotter and stationary sand table built around one shared coaxial under-deck drivetrain (`334 mm` OD, `280 mm` active bed diameter).

## Files
- `cad/output/DualMode_PolarPlotter_Assembly.step` - Full mechanical assembly (`16` printable parts plus NEMA 17s, MG90S servo, `20x20` V-slot, `8 mm` rods, `LM8UU`/`608ZZ`/POM bearings, pulleys, and belts).
- `cad/output/step/` and `cad/output/stl/` - All `16` individual watertight `.step` and `.stl` files (`01_Base_Lower` through `16_Pen_Spiral_Cam`).
- `pcb/` - KiCad 10 carrier board (`PolarPlotter_Carrier.kicad_pro/.kicad_sch/.kicad_pcb`), custom symbol/footprint libraries, `gerbers/`, `PolarPlotter_Carrier.step`, 3D board renders, and `PCB_PINOUT.md`.
- `firmware/` - PlatformIO project for `ESP32-S3-DevKitC-1` (`N8R16`) with `FastAccelStepper`, `TMCStepper`, LittleFS `.thr` playback, and the browser UI (`data/index.html`).
- `docs/images/` - Enclosure, coaxial drive, sand gantry, coaster platter, overhead pen-bridge, and rear PCB port renders.
- `BOM.csv` - Parts list with quantities and supplier links.

![Plotter Mode Preview](docs/images/preview_plotter_mode.png)
![Carrier PCB 3D Top](pcb/pcb_top_3d.png)

## Mechanical Specs
- **Base Coaxial Drive:** Dual `17HS4401` NEMA 17s (`16T -> 60T`, `200 mm` GT2 belts, `C = 60.38 mm`) on stepped `5 mm` decks (`-60.5 mm` Theta, `-72.0 mm` Radial).
- **Sand Radial Gantry:** Non-magnetic `300 mm` `20x20` aluminum V-slot (`Y = -42.0 mm` offset) + `4x` POM V-wheels (`2x` eccentric bores) + `610 mm` GT2 loop across `+-137.5 mm` double-shear idlers; `1.20 mm` air gap below the `2 mm` acrylic sand tray.
- **Overhead Pen Bridge:** Detachable 3-ball Maxwell kinematic seat (`0, 135, 225 deg` bezel V-grooves, dock switch at `10 deg`), twin vertical `320 x 8 mm` chrome rods (`LM8UU`), `16T` `17HS4401` drive (`+-110 mm` sweep), and front-cradled `MG90S` turning a `4..8 mm` spiral cam under the gravity pen sled (`+3.0 mm` lift).
- **Enclosure & I/O:** Open-bottom barrel with `15_Base_Bottom_Plate`, internal `14_PCB_Bay_Cover` dust shield, and a flat `2.5 mm` rear alcove for `USB-C PD 20V`, `24V` barrel jack, `ESP32-S3` USB, tactile buttons, and cooling vents.

## Carrier PCB (`112 x 74 mm`, 2-Layer)
- **Controller & Drivers:** `ESP32-S3-DevKitC-1` (`N8R16`) with `3x` `TMC2208` StepSticks over single-wire UART (`M1` theta, `M2` sand radial, `M3` pen radial) plus shared enable (`ENN`).
- **Dual Power Input:** Schottky-ORed `20V` USB-C PD decoy module and `24V` barrel jack feeding a `5A` polyfuse (`VMOT`) and an `MP1584` `5V` buck converter.
- **Peripherals:** `3x` `A3144` Hall homing headers, bridge dock switch header, `74AHCT125N`-buffered `WS2812B` rim LED header, P-MOSFET high-side switched `MG90S` servo header, spare `I2C` header, and `3` rear tactile buttons (`Home`, `Run/Pause`, `Mode`).

## Firmware (`firmware/`)
- **Motion & Drivers:** `FastAccelStepper` polar planner (`Core 1`), Hall sensor homing, `.thr` playback from LittleFS, and single-wire `TMC2208` setup via `TMCStepper`.
- **Web Control:** LittleFS studio UI (`PolarPlotter-AP` / `polarplotter.local`) with WebSocket telemetry, pattern generators, SVG-to-`.thr` import, and upload blocking during active moves.
