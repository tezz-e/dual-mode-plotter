# Dual-Mode Polar Plotter

A desktop machine that draws with a pen on coasters and paper, or pushes a steel ball through baking soda using a magnet underneath. Both modes share the same motorized base; you just swap the top tray.

![Plotter mode](submission/01_final_render_plotter_mode.png)
![Carrier PCB](submission/pcb_3d_iso.png)

## What is in this repo
- `JOURNAL.md`: build log with pictures (17h 36m total).
- `BOM.csv`: parts list, links, shipping, and total (9,720 INR).
- `cad/src/`: parametric Python/CadQuery source files for all printed parts and checks (`PARAMS.md` lists dimensions).
- `cad/output/DualMode_PolarPlotter_Assembly.step`: full 3D assembly including the enclosure, moving parts, and carrier PCB.
- `cad/output/step/` and `cad/output/stl/`: 57 individual printable parts sized for a 256 x 256 x 256 mm printer (print 36 copies of `30_Splice_Strap_M3.stl`).
- `pcb/`: KiCad 10 carrier board project (`144 x 86 mm`, 2-layer), gerbers, 3D STEP, and [PCB_PINOUT.md](pcb/PCB_PINOUT.md).
- `firmware/`: ESP32-S3 PlatformIO code and local Wi-Fi web UI ([firmware/README.md](firmware/README.md)).
- `submission/`: final renders, PCB layout sheet, 3D PCB renders, and both the full and simplified schematics.
- `docs/images/`: extra previews and `dual_mode_simulation.mp4`.

## Printing notes
- Print `cad/output/stl/31_Fit_Test_Coupon.stl` first to test bearing, magnet, and screw fits on your printer.
- Slice `02_Base_Upper_Bezel_Q*`, `23_Bridge_Drive_Tower`, `24_Bridge_Idler_Tower`, and `25_Pen_Carriage` with build-plate tree supports. Most other parts print flat without supports.
- Stick 4 mm or taller rubber feet under the bottom plate to clear the M3 nuts underneath.
- Test your ball size with the magnet over 2 mm acrylic and baking soda before final assembly.
