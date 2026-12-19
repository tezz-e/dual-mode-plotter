---
title: "Dual plotter"
github: "https://github.com/tezz-e/dual-mode-plotter/tree/main"
description: "A desktop machine that draws with a pen on coasters and paper, or pushes a steel ball through baking soda using a magnet underneath. You swap the top tray to switch between the two."
created_at: "2026-12-12"
total_time: "17h 36m"
---

# December 11, 2026: Outer enclosure block and sizing

I blocked out the outer tub first so I could tell how much space everything inside would get. It's round, a little wider than the sand dish, and thick enough to feel solid.

Instead of one big print, I split the body into a lower shell, a top rim, and a flat bottom lid that bolts on. That lets me reach the motors and wires from underneath later. The rim has a small ledge for the sand tray and two side notches so I can lift the trays out with my fingers.

![](https://fabricate.hackclub-assets.com/959bb3705172479055d3c5969452e33aede5a04bbc49f25d9188b3defe52c071/image-png/preview_outer_rear.png)
![](https://fabricate.hackclub-assets.com/deb6071e5790faa7bf2fdbf66a3ce3a88022b6b87d69685753f1636d5d20a157/image-png/preview_outer_structure.png)

**Total time spent: 3h**

# December 12, 2026: Motor decks and turntable carrier

I fitted the motor shelves and the spinning plate inside the tub today.

Both motors stay bolted down underneath and turn the top through belts. That way no wires spin around or get tangled.

One motor shaft bumped the bottom of the plate, so I moved that shelf down a bit. I also put bearings near the middle to keep the plate centered, with a little slot to nudge one snug, and a few more around the outer wall so it doesn't wobble.

![](https://fabricate.hackclub-assets.com/4b3e6d867625095869d50b997b66b6faf231fec5b8d3f549b66271b9eaa473a8/image-png/preview_coaxial_internals.png)
![](https://fabricate.hackclub-assets.com/3409e9ce3da366da19ff8417b90b5d0d005f180c10452800303028079302abcb/image-png/preview_turntable_seated.png)

**Total time spent: 3h 12m**

# December 13, 2026: Moving arm and swappable trays

I finished the sliding magnet arm and both top trays today.

The rail is aluminum with plastic wheels so the magnet doesn't grab its own track. The belt pulls from both sides, and I pushed the rail forward a little so the wheels clear the middle parts.

The sand tray sits just above the magnets on a thin sheet of clear plastic. To switch to pen drawing, I lift that tray off and drop the coaster plate in. There's a small plug for the middle spot when I want a flat surface.

![](https://fabricate.hackclub-assets.com/d80b5886fd3fe05ceae7dc13286c67c96b3e0c953ccd33013335c00098257343/image-png/preview_sand_vslot_gantry.png)
![](https://fabricate.hackclub-assets.com/fb9a6e63adc25a6f7f6ca3d25e8d9bd06a0ee4f2b6906ab1dd9618c9a00b5527/image-png/preview_coaster_platter.png)
![](https://fabricate.hackclub-assets.com/b9a958dc965379bad3f2e6bd7b4ce6ab85125720126b55202624c5cc1e0dbe0e/image-png/preview_sand_dish.png)

**Total time spent: 3h 12m**

# December 14, 2026: Finished the CAD design

I wrapped up the lift-off pen bridge and the back panel of the base.

The bridge sits on three small steel balls inside grooves on the rim, with a tiny switch beside one groove so the machine knows when it's on. Checking real motor and servo shapes showed two bumps. The left bridge motor sat too far back to reach the belt, so I slid it forward. The pen lift servo hit a rail on the side, so I moved it to the front. Now it turns a small cam that lifts the pen up and lets gravity set it back down on uneven coasters.

On the back of the base, I cut openings for power, USB, buttons, and air vents over the electronics.

![](https://fabricate.hackclub-assets.com/e30bedbde28b2956ef61324dca0d9aa3a1715c0fa8e14635f12c742e808ac154/image-png/withfullfinal.png)

**Total time spent: 3h**

# December 16, 2026: Carrier PCB

I laid out a simple circuit board in KiCad so the main board, motor drivers, and power parts plug into one spot instead of a mess of loose wires. Both power plugs and the three buttons sit along the back edge to line up with the cutouts on the base.

![](https://fabricate.hackclub-assets.com/e50cfe00a7312a382cbbe9645d13bae47eb5b5fde0b122e6a2fb8eb12dff1ab6/image-png/pcb_top_3d.png)

**Total time spent: 1h 12m**

# December 18, 2026: UI and firmware

I wrote the code that runs the motors, homing sensors, pen lift, and lights. It can trace pattern files and hosts a plain web page over Wi-Fi so I can upload drawings and move it from a phone or laptop.

![](https://fabricate.hackclub-assets.com/aefdd0897f2986f7eb44800266bae633832e449d442911a3b92c5b8fc0f2820c/image-png/preview_web_ui.png)

**Total time spent: 4h**
