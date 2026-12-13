# Dual-Mode Polar Plotter

Desktop polar plotter and stationary sand table built around one shared coaxial under-deck drivetrain (`334 mm` OD, `280 mm` active bed diameter).

## Files
- `cad/output/DualMode_Sand_And_Beds.step` - Base, coaxial drive, `20x20` V-slot radial sled, stationary acrylic sand dish, and removable coaster platter (`01`–`08`, `13`, `15`).
- `cad/output/step/` and `cad/output/stl/` - Individual printable CAD exports.
- `docs/images/` - Assembly renders for base drive, radial gantry, sand dish, and coaster platter.
- `BOM.csv` - Parts list with quantities and supplier links.

## Mechanical Specs
- `16T -> 60T` coaxial GT2 drives (`200 mm` belts, `C = 60.38 mm`) on stepped `5 mm` decks (`Z = -60.5 mm` Theta, `Z = -72.0 mm` Radial).
- Radial sand axis uses a `300 mm` `20x20` aluminum V-slot offset `-42.0 mm` in Y so the `4x` POM V-wheels clear the center `20T` pulley (`610 mm` GT2 belt across `+-137.5 mm` double-shear clevis idlers).
- Stacked `15x5 mm` N52 magnets sit `1.20 mm` below the stationary `2 mm` acrylic sand tray; swapping beds drops the `288 mm` coaster platter onto three `R = 122 mm` conical sockets.
