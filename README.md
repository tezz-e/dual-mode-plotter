# Dual-Mode Polar Plotter

Desktop polar plotter and stationary sand table built around one shared coaxial under-deck drivetrain (`334 mm` OD, `280 mm` active bed diameter).

## Files
- `cad/output/DualMode_Coaxial_Base.step` - Coaxial drive base assembly (`01_Base_Lower`, `02_Base_Upper_Bezel`, `03_Theta_Carrier`, `15_Base_Bottom_Plate`, dual `17HS4401` NEMA 17 steppers, `16T -> 60T` GT2 belts, `8 mm` coaxial shaft, and `8x 608ZZ` bearings).
- `cad/output/step/` and `cad/output/stl/` - Individual printable CAD exports.
- `docs/images/` - Outer shell and coaxial drivetrain renders.
- `BOM.csv` - Parts list with quantities and supplier links.

## Drivetrain Specs
- `16T -> 60T` GT2 drives (`200 mm` closed-loop belts, `C = 60.38 mm`) on stepped `5 mm` motor decks (`Z = -60.5 mm` Theta, `Z = -72.0 mm` Radial).
- Coaxial coupling: `r = r0 + Rp*(phi - theta)` via an inner `8 mm` shaft through dual `608ZZ` bearings in the center column.
- `3x 608ZZ` radial centering rollers (`R = 25 mm`, slotted preload at `0 deg`) and `3x 608ZZ` perimeter support rollers (`R = 132 mm`).
