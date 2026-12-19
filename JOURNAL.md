---
title: "Dual plotter"
github: "https://github.com/tezz-e/dual-mode-plotter/tree/main"
description: "A desktop polar plotter that switches between two beds on the same  base: a stationary  baking-soda sand dish driven magnetically from underneath, and a rotating coaster and paper platter with a removable pen bridge. It is supposed to be able to draw patterns with a pen or with a magnetic ball on sand/baking soda.."
created_at: "2026-12-12"
total_time: "17h 36m"
---

# December 11, 2026: Outer enclosure block  and sizing

roughed out the outer shell first so I'd know how much room I have for all the guts later. It's basically a round tub a bit wider than the sand area, with sturdy walls.

Rather than printing one giant piece, I split it into a bottom half, a top ring, and a flat lid on the underside that bolts on. That way I can still get to the motors and wiring from below once it's all closed up. The top ring has a small ledge to hold the sand tray, plus two little cutouts on opposite sides so I can get my fingers in to lift the trays out.

![](https://fabricate.hackclub-assets.com/959bb3705172479055d3c5969452e33aede5a04bbc49f25d9188b3defe52c071/image-png/preview_outer_rear.png)
![](https://fabricate.hackclub-assets.com/deb6071e5790faa7bf2fdbf66a3ce3a88022b6b87d69685753f1636d5d20a157/image-png/preview_outer_structure.png)

**Total time spent: 3h**

# December 12, 2026: Motor decks and turntable carrier

got the motor shelves and the spinning plate fitted inside the main body today.

I kept both motors bolted down underneath and linked them with belts instead of putting a motor on the spinning plate itself. That way I don't have to deal with wires twisting up while it turns.

One of the motor shafts was poking the bottom of the spinning plate, so I dropped that shelf down a little to give it room. I also tucked three little bearings around the middle to keep it centered, with one on a slot so I can nudge it tight, and put three more out near the wall so the edge doesn't tip.

![](https://fabricate.hackclub-assets.com/4b3e6d867625095869d50b997b66b6faf231fec5b8d3f549b66271b9eaa473a8/image-png/preview_coaxial_internals.png)
![](https://fabricate.hackclub-assets.com/3409e9ce3da366da19ff8417b90b5d0d005f180c10452800303028079302abcb/image-png/preview_turntable_seated.png)

**Total time spent: 3h 12m**

# December 13, 2026: V-slot sand gantry and swappable beds

finished the moving arm and both top trays today.

I went with aluminum and plastic wheels instead of steel so the magnets underneath don't clamp onto the track. The belt pulls from both sides now so it stops trying to bend the pins.

I had to shove the rail further forward because the wheels kept bumping into the middle spinning bits, and I dropped the seam on the case a little so everything clears the outer edge.

For the top, the sand dish hovers just above the magnets on a thin sheet of clear plastic. When I want to switch to drawing mode, I lift that tray off and drop the coaster plate in. There's a little plug for the middle if I just want a flat surface.

![](https://fabricate.hackclub-assets.com/d80b5886fd3fe05ceae7dc13286c67c96b3e0c953ccd33013335c00098257343/image-png/preview_sand_vslot_gantry.png)
![](https://fabricate.hackclub-assets.com/fb9a6e63adc25a6f7f6ca3d25e8d9bd06a0ee4f2b6906ab1dd9618c9a00b5527/image-png/preview_coaster_platter.png)
![](https://fabricate.hackclub-assets.com/b9a958dc965379bad3f2e6bd7b4ce6ab85125720126b55202624c5cc1e0dbe0e/image-png/preview_sand_dish.png)

**Total time spent: 3h 12m**

# December 14, 2026: finished the cad design

got the removable pen bridge and the back wall of the base done

the bridge sits on three 6 mm steel balls in V-grooves on the top rim, with a microswitch pocket next to one groove so the controller knows when it's mounted. Checking the real NEMA 17 and MG90S models turned up a couple of fit issues. On the left bridge tower, the motor plate sat too far back for a 24 mm shaft to reach the belt, so I shifted it closer to the belt side. Side-mounting the MG90S also ran into the upper 8 mm rod, which went away once I moved the servo onto a front bracket. Now it spins a 4 to 8 mm spiral cam under the top lip of the pen sled for around 3 mm of lift. Letting gravity hold the pen down keeps it from binding on uneven coasters, and a notch in the side of the sled stops the cam from rubbing through its swing.

On the lower barrel I cut out the flat rear panel for the USB-C ports and barrel jack, along with the button holes and a vented dust cover over the electronics bay.

![](https://fabricate.hackclub-assets.com/e30bedbde28b2956ef61324dca0d9aa3a1715c0fa8e14635f12c742e808ac154/image-png/withfullfinal.png)

**Total time spent: 3h**

# December 16, 2026: carrier pcb

made a 2-layer carrier PCB in KiCad to hold the ESP32-S3 DevKitC, three TMC2208 drivers, a 5V buck module, and headers for the motors, Hall sensors, servo, and LEDs. Added both a 20V USB-C PD input and a 24V barrel jack with diodes on the back edge along with the three buttons, lined up with the cutouts on the base.

![](https://fabricate.hackclub-assets.com/e50cfe00a7312a382cbbe9645d13bae47eb5b5fde0b122e6a2fb8eb12dff1ab6/image-png/pcb_top_3d.png)

**Total time spent: 1h 12m**

# December 18, 2026: ui and firmware 

Set up the pins for the three TMC2208 drivers, Hall sensors, servo cam, buttons, and rim LEDs, and got a polar motion loop compiling with homing and .thr playback also added a plain local web page on LittleFS for uploading patterns or SVGs and jogging the axes over Wi-F

![](https://fabricate.hackclub-assets.com/aefdd0897f2986f7eb44800266bae633832e449d442911a3b92c5b8fc0f2820c/image-png/preview_web_ui.png)

**Total time spent: 4h**
