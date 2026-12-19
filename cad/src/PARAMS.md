# Dual-Mode Polar Plotter V2 Parameters

*Build plate target:* `256 x 256 x 256 mm` (57 printable STLs `<= 242 x 242 x 92 mm`, watertight, single solid, 0 unintended collisions in `audit_assembly.py`).

## 1. Key Envelope, Split Strategy & Honest Reaches
| Parameter | Value | Notes |
|---|---|---|
| `housing_od` / `bezel_od` | `334 mm` | Preserves `300 mm` V-slot & `144 × 86 mm` PCB; split into `4× 90°` bolted arcs |
| `bezel_id` / `ledge_id` | `294 mm` / `278 mm` | Drops `291.5 mm` split sand dish rim (`1.25 mm` radial gap) |
| `sand_dish_acrylic_d` | `288 mm` | `2 mm` clear acrylic disc (`282 mm` ID rim, `1.20 mm` air gap above magnets) |
| **True Sand Reach** | `r = -102..+102 mm` (centered **`mag_x = 0.0 mm`** → **`204 mm` dia symmetric!**) | Leaves `39 mm` rim margin inside `282 mm` dish ID; verified clear to `±105 mm` |
| **True Pen Reach** | `x = -108..+108 mm` (**`216 mm` dia**) | Covers `95 mm` coasters + round art up to `Ø216 mm` (cleared `-105..+108`, touches NEMA 17 at `-112`) |
| `coaster_platen_od` | `288 mm` | `Ø140 mm` seamless center hub + `4×` flat outer quadrants + `3×` bolt-on legs (`+4.80 mm` above bezel ledge; `M3` SHCS heads `+1.00 mm` clear above `Magnet_Sled`!) |
| `base_height` | `151.2 mm` total (`-134.0` tabletop to `+17.2` bezel top) | Extra `8 mm` depth vs V1 clears M8 nuts, 16 mm pulley hubs, and PCB pins (`5.8 mm` gap!) |
| `pcb_size` | **`144.0 × 86.0 mm`** | Verified from `PolarPlotter_Carrier.kicad_pcb` (`H1–H4` at `(±67, 64 & 140)`) |

## 2. Vertical Z-Stack (`Z = 0.0` = Top of Stacked `15×5 mm` N52 Magnets)
| Z Range (mm) | Component | Notes |
|---|---|---|
| `+6.0` to `+12.0` | `Coaster_Platter` (6 mm rigid) | `+4.80 mm` above bezel ledge (`+1.20`); underside straps `+4.0..+6.0` + `M3` SHCS heads `+1.0..+4.0` clear `Magnet_Sled` by `+1.00 mm`; top `+8.0 mm` clear below `Pen_Carriage` |
| `+1.2` to `+3.2` | `Sand_Dish` `2 mm` acrylic disc | Stationary, seated on `45°`-chamfered bezel ledge (`Z = -6.0..+1.2`) |
| `0.0` to `+1.2` | Air gap | `1.20 mm` clearance (`3.20 mm` total magnet-to-ball) |
| `-10.0` to `0.0` | `2× 15×5 mm` N52 magnets | Centered in `11_Magnet_Sled` pocket (`X = 0.0 mm`; belt clamp shifted to `X = -19.0 mm`) |
| `-10.54` to `-5.54` | `11_Magnet_Sled` plate (`5 mm`) | Exact **`6.35 mm`** spacer gap to `POM` V-wheels (`Z_center = -22.0`, `±19.85 mm` = `39.70 mm` Mini-V spec!) |
| `-32.0` to `-12.0` | `300 mm` `20×20` Aluminum V-Slot (`Y = -42.0`) | `4× M5` T-nuts down into `Theta_Carrier`; non-colliding `VSlot_Idler` saddles wrap top & `-Y` only! |
| `-32.0` to `-28.0` | `10_Theta_Bearing_Cap` | Carries `3× M8` bolts for open-pocket center `608ZZ` bearings (`90°, 210°, 330°` @ `R = 25 mm`) |
| `-40.0` to `-32.0` | `Theta_Carrier` (`Ø110` hub + `4×` flat quadrants) | Open `Ø24.5 mm` cutouts for `3×` center `608ZZ` (`0.0 mm³` clash, `8.5 mm` clear of V-slot!) |
| `-49.5` to `-40.0` | `07_Theta_60T_Hub` (standalone flat `60T` pulley) | Bolts up w/ `3× M3` at `30°, 150°, 270°` (`R = 25.5 mm`, `9.5 mm` clear of `608ZZ`!) |
| `-58.0` to `-52.0` | `03_Spider_Hub` + `2× 03_Spider_Arm` (`60°/240°`) | Bolted 3-piece flat spider (`Ø28 mm` `col_top` to `-32.5`); **zero clash** w/ `30/150/270°` rollers! |
| `-65.0` to `-46.0` | `3× 06_Roller_Block` (`R = 132 mm`, `30/150/270°`) | Corrected `9.2 × 30 mm` radial-axis clevis slots (`0.0 mm³` clash w/ `608ZZ`!) |
| `-68.5` to `-63.5` | `04_Motor_Theta_Bracket` (`+60.37, 0`) | Flat bolted bracket on `45°` wall shelf (`17HS4401` body `-108.5..-68.5`) |
| `-80.0` to `-75.0` | `05_Motor_R_Bracket` (`-60.37, 0`) | Flat bolted bracket on `45°` wall shelf (`17HS4401` body `-120.0..-80.0`, `10 mm` above floor!) |
| `-74.0` to `-62.0` | Coaxial `60T 8 mm` aluminum pulley | `Ø8 mm` steel shaft `-96..-16` on `2× 608ZZ` (`-86.5`, `-54.5`) |
| `-84.0` to `-81.0` | `20_PCB_Bay_Cover` dust shield | Exhaust vents below at `Z = -96` actually vent the `TMC2208` bay! |
| `-116.0` to `-114.4` | `PolarPlotter_Carrier` PCB (`144×86 mm`) | Pins stop at `-124.2` (`5.8 mm` clear above floor); `3×` bell-crank levers (`29_Button_Lever`) actuate vertical `SW1–SW3`! |
| `-134.0` to `-130.0` | `21_Lower_Bearing_Hub` + `4× 22_Bottom_Plate_Q*` | Flat `0%`-overhang quadrants split @ `[15, 105, 195, 285]°` (`≥ 15°` clear of all 7 perimeter M3 bolts, `1.84 mm` clear of cooling vents, `23.28 mm` clear of PCB posts); `12×` splice straps on top inside barrel (`Z = -130..-128`, `+3.85 mm` clear below PCB pins) |

## 2b. Split-Ring Fastener & Unified Splice Strap Summary
All split discs share **one identical printed strap:** `30_Splice_Strap_M3.stl` (**`36.0 × 12.0 × 2.0 mm`**, exact **`24.0 mm`** hole-to-hole pitch, `0.0%` overhang — **print `36×` copies!**). `audit_assembly.py` verifies `0.0000 mm` pitch error and `0` missing/blocked mating holes across all 36 placed instances (`32_/33_/34_*`):
| Sub-assembly | Joint Method | Z Plane (mm) | Fasteners |
|---|---|---|---|
| `21_Lower_Bearing_Hub` + `4× 22_Bottom_Plate_Q*` | `12× 30_Splice_Strap_M3` (`8` radial `R=44→68`, `4` seam `R=138`) | `-130.0..-128.0` (inside barrel, flat bottom) | `24× M3×8–10 mm` SHCS + nuts (`+0.85 mm` below PCB pins w/ SHCS, `+2.20 mm` w/ button head; **add `≥ 4 mm` rubber feet** since nuts reach `-136.4 mm`!) |
| `08_Theta_Hub_Plate` + `4× 09_Theta_Carrier_Q*` | `12× 30_Splice_Strap_M3` (`8` radial `R=44→68`, `4` seam `R=114`) | `-42.0..-40.0` (underside) | `24× M3×6–8 mm` SHCS + **`24× M3` heat-set inserts** (`Z=-40..-34.2`, flush `Z=-32.0` top under `20×20` V-Slot!) |
| `16_Coaster_Hub_Plate` + `4× 17_Coaster_Platter_Q*` | `12× 30_Splice_Strap_M3` (`8` radial `R=59→83`, `4` seam `R=108`) | `+4.00..+6.00` (underside, SHCS heads `+1.00 mm` over `Magnet_Sled`) | `24× M3×6–8 mm` SHCS + `24× M3` heat-set inserts |
| `4× 01_Base_Lower_Q*` | Built-in vertical internal flanges (`45/135/225/315°`, `3/seam`) | `-116, -84, -52` | `12× M3×14 mm` SHCS + nuts (plus `7× M3` down into Bottom Plate) |
| `4× 02_Base_Upper_Bezel_Q*` | Built-in horizontal seam tabs (`67.5/157.5/247.5/337.5°`) | `-35.5` | `4× M3×14 mm` SHCS + nuts (plus `8× M3` + inserts down into Barrel) |
| `4× 15_Sand_Dish_Rim_Q*` | Integral alignment tongue/notch + silicone/acrylic cement | `+1.2..+17.2` | Glued/sealed onto `288 mm` acrylic disc |
*(Split-joint subtotal alone: **`103× M3` screws** — buy a `150–200 pc` M3 SHCS assortment + `100` heat-set inserts + `100` M3 nuts.)*

## 3. Exact Verified GT2 Belt Math (Zero Residuals)
- **Coaxial $\theta$ (`16T → 60T`):** `C = 60.37 mm` → **`L = 200.00 mm`** (`200 mm` BOM, `err = +0.00 mm`).
- **Coaxial $r$ (`16T → 60T`):** `C = 60.37 mm` → **`L = 200.00 mm`** (`200 mm` BOM, `err = +0.00 mm`).
- **Sand $r$ omega-wrap (`20T` center + `±21.5, -0.5` `Ø14` idlers + `20T` end idlers `±139.71, +14.0`):** **`L = 610.02 mm`** (`610 mm` BOM, `err = +0.02 mm`; `±3.0 mm` tensioner adjusts `598.1..622.0 mm`!).
- **Pen $r$ (`16T @ X=-139.0` → `20T @ X=+148.0`, `C = 287.00 mm`):** **`L = 610.01 mm`** (`610 mm` BOM, `err = +0.01 mm`; `±3.5 mm` tensioner adjusts `603.0..617.0 mm`!).

## 4. Overhead Maxwell Pen Bridge V2
- **Kinematic Mount:** `3× 6 mm` steel balls at `R = 157 mm` (`0°, 135°, 225°`), `3.96 mm` captured pockets → **`+1.20 mm` foot-to-bezel gap**; `2× M3` thumb-latch holes (`18°`, `180°`); `SW_DOCK` (`10°`) w/ `2× M2` holes, wire exit, and trigger nub; `WS2812B` wire exit at `115°`.
- **X-Rail (`Pen r`):** `2× 320 × 8 mm` chrome rods at **`Z = 31.0 & 83.0 mm`** (`52 mm` vertical spacing → **`+3.65 mm` clear** around all 4 NEMA 17 M3 screw heads!), `4× LM8UU` (zip-tie + split pinch), `18 mm` tall belt pass + 2-piece bolted GT2 belt clamp (`26_Pen_Belt_Clamp`), `19 mm` double-shear idler slot (`Z = 47.5..66.5`).
- **Z-Axis (`polar_coaster.stp`-style):** `2× 60 × 3 mm` smooth steel rods (`X = ±20.0, Y = -2.0`) + **`4× LM3UU`** linear bearings + light compression spring + `MG90S` front-cradled outboard wing turning `28_Pen_Spiral_Cam` (`M2` horn screw + horn arm slot, `0° → 180°` = **`0.00 → +3.00 mm` lift**, `0.0 mm³` collision!).

## 5. Printability & Pre-Print Coupon
- **Print `31_Fit_Test_Coupon.stl` first** (`96 × 60 × 10 mm`) to dial in `608ZZ`, `LM8UU`, `LM3UU`, `M3` heat-set insert, `M5` hex-nut trap, `15×5 mm` N52 magnet, and `6 mm` Maxwell V-groove fits on your printer/filament.
- **Note on supports:** Base quadrants (`0.1–1.8%` flat OH), spider, motor brackets, roller blocks, theta quadrants, platter, bottom plate, hubs, clamps, cam, levers, and coupon print essentially **support-free**; `02_Base_Upper_Bezel_Q*` (`9.8–10.3%` inner LED groove), `23_Bridge_Drive_Tower` (`13.4%`), `24_Bridge_Idler_Tower` (`15.6%`), and `25_Pen_Carriage` (`10.6%`) should be sliced with **tree supports (build plate only)**.
