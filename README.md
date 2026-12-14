# Dual-Mode Polar Plotter

Desktop polar plotter and stationary sand table built around one shared coaxial under-deck drivetrain (`334 mm` OD, `280 mm` active bed diameter).

## Files
- `cad/output/DualMode_PolarPlotter_Assembly.step` - Full mechanical assembly (`16` printable parts plus NEMA 17s, MG90S servo, `20x20` V-slot, `8 mm` rods, `LM8UU`/`608ZZ`/POM bearings, pulleys, and belts).
- `cad/output/step/` and `cad/output/stl/` - All `16` individual watertight `.step` and `.stl` files (`01_Base_Lower` through `16_Pen_Spiral_Cam`).
- `docs/images/` - Enclosure, coaxial drive, sand gantry, coaster platter, and overhead pen-bridge renders.
- `BOM.csv` - Parts list with quantities and supplier links.

## Mechanical Specs
- **Base Coaxial Drive:** Dual `17HS4401` NEMA 17s (`16T -> 60T`, `200 mm` GT2 belts, `C = 60.38 mm`) on stepped `5 mm` decks (`-60.5 mm` Theta, `-72.0 mm` Radial).
- **Sand Radial Gantry:** Non-magnetic `300 mm` `20x20` aluminum V-slot (`Y = -42.0 mm` offset) + `4x` POM V-wheels (`2x` eccentric bores) + `610 mm` GT2 loop across `+-137.5 mm` double-shear idlers; `1.20 mm` air gap below the `2 mm` acrylic sand tray.
- **Overhead Pen Bridge:** Detachable 3-ball Maxwell kinematic seat (`0, 135, 225 deg` bezel V-grooves, dock switch at `10 deg`), twin vertical `320 x 8 mm` chrome rods (`LM8UU`), `16T` `17HS4401` drive (`+-110 mm` sweep), and front-cradled `MG90S` turning a `4..8 mm` spiral cam under the gravity pen sled (`+3.0 mm` lift).
- **Enclosure & I/O:** Open-bottom barrel with `15_Base_Bottom_Plate`, internal `14_PCB_Bay_Cover` dust shield, and a flat `2.5 mm` rear alcove for `USB-C PD 20V`, `24V` barrel jack, `ESP32-S3` USB, tactile buttons, and cooling vents.
