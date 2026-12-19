"""
Master V2 Build & Export Script for Dual-Mode Polar Plotter (256x256 mm build plate!).
Exports:
  - Individual printable STEP + STL files (flat print-oriented on Z=0 for STLs!)
  - Full colored Assembly STEP (DualMode_PolarPlotter_Assembly.step)
  - Hardware reference STLs (_HW_*.stl) for unforgiving all-pairs audit_assembly.py
  - Clean matplotlib / pyrender multi-angle PNG renders
"""
import os
import math
import cadquery as cq
import trimesh
import numpy as np

import params as p
from parts_gt2 import (
    polar_xy,
    build_gt2_pulley_ring,
    build_bearing_608zz,
    build_pom_v_wheel,
    build_lm8uu,
    build_lm3uu,
    build_nema17_17hs4401,
)
from parts_base import (
    build_base_lower_quadrant,
    build_base_upper_bezel_quadrant,
    build_coaxial_spider_deck_parts,
    build_motor_bracket,
    build_perimeter_roller_block,
    build_rear_button_lever,
)
from parts_coaxial import (
    build_theta_60t_hub,
    build_theta_hub_plate,
    build_theta_carrier_quadrant,
    build_theta_bearing_cap_ring,
    build_magnet_sled,
    build_sand_belt_clamp_cap,
    build_vslot_end_idler,
    theta_strap_specs,
)
from parts_beds import (
    build_sand_dish_rim_quadrant,
    build_coaster_hub_plate,
    build_coaster_platter_quadrant,
    build_platter_locating_leg,
    build_coaster_flush_plug,
    build_pcb_bay_cover,
    build_lower_bearing_hub,
    build_base_bottom_plate_quadrant,
    build_splice_strap,
    build_fit_test_coupon,
    platter_strap_specs,
    bottom_strap_specs,
)
from parts_bridge import (
    build_bridge_drive_tower,
    build_bridge_idler_tower,
    build_pen_carriage,
    build_pen_belt_clamp_cap,
    build_pen_sled,
    build_pen_spiral_cam,
)

OUT_DIR = os.path.join(os.path.dirname(__file__), "output")
STEP_DIR = os.path.join(OUT_DIR, "step")
STL_DIR = os.path.join(OUT_DIR, "stl")
os.makedirs(STEP_DIR, exist_ok=True)
os.makedirs(STL_DIR, exist_ok=True)


def _clean_old_exports():
    for d in (STEP_DIR, STL_DIR):
        for fn in os.listdir(d):
            if fn.endswith((".step", ".stl")):
                os.remove(os.path.join(d, fn))


def _orient_and_ground(solid: cq.Workplane, rot_spec=None) -> cq.Workplane:
    """Rotate part into its optimal flat FDM print orientation and place bottom at Z = 0."""
    s = solid
    if rot_spec is not None:
        axis, deg = rot_spec
        s = s.rotate((0, 0, 0), axis, deg)
    bb = s.val().BoundingBox()
    return s.translate((-(bb.xmin + bb.xmax) / 2.0, -(bb.ymin + bb.ymax) / 2.0, -bb.zmin))


def _hw_belt_loop_xy(x1, y1, r1, x2, y2, r2, z_bot, h=6.0) -> cq.Workplane:
    dx, dy = x2 - x1, y2 - y1
    dist = math.hypot(dx, dy)
    ux, uy = dx / dist, dy / dist
    nx, ny = -uy, ux
    pts_out = [
        (x1 + nx * (r1 + 1.3), y1 + ny * (r1 + 1.3)),
        (x2 + nx * (r2 + 1.3), y2 + ny * (r2 + 1.3)),
        (x2 - nx * (r2 + 1.3), y2 - ny * (r2 + 1.3)),
        (x1 - nx * (r1 + 1.3), y1 - ny * (r1 + 1.3)),
    ]
    pts_in = [
        (x1 + nx * r1, y1 + ny * r1),
        (x2 + nx * r2, y2 + ny * r2),
        (x2 - nx * r2, y2 - ny * r2),
        (x1 - nx * r1, y1 - ny * r1),
    ]
    outer = (
        cq.Workplane("XY").workplane(offset=z_bot).polyline(pts_out).close().extrude(h)
        .union(cq.Workplane("XY").workplane(offset=z_bot).center(x1, y1).circle(r1 + 1.3).extrude(h))
        .union(cq.Workplane("XY").workplane(offset=z_bot).center(x2, y2).circle(r2 + 1.3).extrude(h))
    )
    inner = (
        cq.Workplane("XY").workplane(offset=z_bot - 0.5).polyline(pts_in).close().extrude(h + 1.0)
        .union(cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(x1, y1).circle(r1).extrude(h + 1.0))
        .union(cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(x2, y2).circle(r2).extrude(h + 1.0))
    )
    return outer.cut(inner)


def _hw_belt_pen() -> cq.Workplane:
    """Visual Pen GT2 belt loop wrapping 16T @ PEN_MOTOR_X and 20T @ PEN_IDLER_X (Z=57, Y=-18)."""
    x1, r1 = p.PEN_MOTOR_X, 16 * 2.0 / (2.0 * math.pi)
    x2, r2 = p.PEN_IDLER_X, 20 * 2.0 / (2.0 * math.pi)
    loop_xy = _hw_belt_loop_xy(x1, 0.0, r1, x2, 0.0, r2, z_bot=-3.0, h=6.0)
    # Rotate loop from XY plane to XZ plane (belt normal along Y!)
    return loop_xy.rotate((0, 0, 0), (1, 0, 0), 90.0).translate((0.0, p.PEN_ROD_Y, p.PEN_BELT_Z))


def build_all_parts():
    """Return dict of {name: (assembled_solid, rgba, print_rot_spec)}."""
    dark = (0.18, 0.20, 0.24, 1.0)
    slate = (0.24, 0.27, 0.32, 1.0)
    blue = (0.15, 0.45, 0.72, 1.0)
    orange = (0.90, 0.36, 0.14, 1.0)
    amber = (0.86, 0.58, 0.16, 1.0)
    ivory = (0.85, 0.85, 0.82, 1.0)
    green = (0.20, 0.64, 0.45, 1.0)
    yellow = (0.94, 0.76, 0.20, 1.0)
    red = (0.85, 0.18, 0.18, 1.0)

    parts = {}
    # 01 Base Lower (4 bolted quadrants)
    for q in range(4):
        parts[f"01_Base_Lower_Q{q}"] = (build_base_lower_quadrant(q), dark, None)
    # 02 Base Upper Bezel (4 bolted quadrants, print FLIPPED upside-down -> 0 overhang!)
    for q in range(4):
        parts[f"02_Base_Upper_Bezel_Q{q}"] = (build_base_upper_bezel_quadrant(q), slate, ((1, 0, 0), 180.0))
    # 03 Modular flat drive internals (3-piece split spider fits easily on 256x256!)
    sp_hub, sp_a0, sp_a1 = build_coaxial_spider_deck_parts()
    parts["03_Spider_Hub"] = (sp_hub, dark, None)
    parts["03_Spider_Arm_0"] = (sp_a0, dark, ((1, 0, 0), 180.0))
    parts["03_Spider_Arm_1"] = (sp_a1, dark, ((1, 0, 0), 180.0))
    parts["04_Motor_Theta_Bracket"] = (build_motor_bracket(True), slate, None)
    parts["05_Motor_R_Bracket"] = (build_motor_bracket(False), slate, None)
    for i, ang in enumerate([30.0, 150.0, 270.0]):
        parts[f"06_Roller_Block_{i}"] = (build_perimeter_roller_block(ang), slate, None)

    # 07-10 Theta Carrier (flat 60T hub + center hub + 4 quadrants + bearing cap ring)
    parts["07_Theta_60T_Hub"] = (build_theta_60t_hub(), amber, None)
    parts["08_Theta_Hub_Plate"] = (build_theta_hub_plate(), blue, None)
    for q in range(4):
        parts[f"09_Theta_Carrier_Q{q}"] = (build_theta_carrier_quadrant(q), blue, None)
    parts["10_Theta_Bearing_Cap"] = (build_theta_bearing_cap_ring(), amber, None)

    # 11-14 Sand Gantry
    parts["11_Magnet_Sled"] = (build_magnet_sled(), orange, None)
    parts["12_Sand_Belt_Clamp"] = (build_sand_belt_clamp_cap(), red, None)
    parts["13_VSlot_Idler_Pos"] = (build_vslot_end_idler(1), amber, ((1, 0, 0), 180.0))
    parts["14_VSlot_Idler_Neg"] = (build_vslot_end_idler(-1), amber, ((1, 0, 0), 180.0))

    # 15 Sand Dish Rim (4 arcs)
    for q in range(4):
        parts[f"15_Sand_Dish_Rim_Q{q}"] = (build_sand_dish_rim_quadrant(q), ivory, ((1, 0, 0), 180.0))

    # 16-19 Coaster Platter (center hub + 4 quadrants + 3 bolt-on legs + flush plug)
    parts["16_Coaster_Hub_Plate"] = (build_coaster_hub_plate(), green, None)
    for q in range(4):
        parts[f"17_Coaster_Platter_Q{q}"] = (build_coaster_platter_quadrant(q), green, None)
    for i, ang in enumerate(p.COASTER_LEG_ANGLES):
        parts[f"18_Platter_Leg_{i}"] = (build_platter_locating_leg(ang), green, ((1, 0, 0), 180.0))
    parts["19_Coaster_Flush_Plug"] = (build_coaster_flush_plug(), green, None)

    # 20-23 Service Panels & Base Bottom Plate (center hub + 4 quadrants + PCB cover)
    parts["20_PCB_Bay_Cover"] = (build_pcb_bay_cover(), slate, None)
    parts["21_Lower_Bearing_Hub"] = (build_lower_bearing_hub(), dark, None)
    for q in range(4):
        parts[f"22_Bottom_Plate_Q{q}"] = (build_base_bottom_plate_quadrant(q), dark, None)

    # 23-29 Overhead Pen Bridge
    parts["23_Bridge_Drive_Tower"] = (build_bridge_drive_tower(), dark, None)
    parts["24_Bridge_Idler_Tower"] = (build_bridge_idler_tower(), dark, None)
    parts["25_Pen_Carriage"] = (build_pen_carriage(), orange, None)
    parts["26_Pen_Belt_Clamp"] = (build_pen_belt_clamp_cap(), red, None)
    parts["27_Pen_Sled"] = (build_pen_sled(), yellow, None)
    parts["28_Pen_Spiral_Cam"] = (build_pen_spiral_cam(), red, ((1, 0, 0), 90.0))

    # 29-31 Rear button levers (3x), Splice straps (representative), Calibration Coupon
    for i, bx in enumerate(p.PCB_SW_X):
        lv = build_rear_button_lever().translate((bx, 141.0, -100.0))
        parts[f"29_Button_Lever_{i}"] = (lv, red, ((0, 1, 0), 90.0))

    # Representative standalone printable utility parts (exported flat to STL/STEP, excluded from collision!)
    parts["30_Splice_Strap_M3"] = (build_splice_strap(), amber, None)
    parts["31_Fit_Test_Coupon"] = (build_fit_test_coupon(), ivory, None)
    return parts


def build_placed_straps():
    """Instantiate all 36 placed instances of the unified 36x12x2.0 mm (24.0 mm pitch) M3 splice strap."""
    strap_color = (0.86, 0.58, 0.16, 1.0)
    base_strap = build_splice_strap()
    placed = {}
    groups = [
        ("32_Bottom_Strap", bottom_strap_specs(), p.BASE_BOT_Z + p.BASE_BOT_T),         # Z=-130.0..-128.0 (inside barrel)
        ("33_Theta_Strap", theta_strap_specs(), p.THETA_CARRIER_BOT_Z - p.SPLICE_T),     # Z=-42.0..-40.0 (underside)
        ("34_Platter_Strap", platter_strap_specs(), p.COASTER_BOT_Z - p.SPLICE_T),       # Z=+0.40..+2.40 (underside)
    ]
    for prefix, specs, z_bot in groups:
        for i, (cx, cy, rot_deg, _h1, _h2) in enumerate(specs):
            s = base_strap.rotate((0, 0, 0), (0, 0, 1), rot_deg).translate((cx, cy, z_bot))
            placed[f"{prefix}_{i:02d}"] = (s, strap_color)
    return placed


def build_hardware_parts():
    hw = {}
    m_theta = build_nema17_17hs4401(24.0, True).translate((*p.MOTOR_THETA_XY, p.MOTOR_THETA_DECK_Z - p.BASE_DECK_T))
    m_r = build_nema17_17hs4401(24.0, True).translate((*p.MOTOR_R_XY, p.MOTOR_R_DECK_Z - p.BASE_DECK_T))
    m_pen = (
        build_nema17_17hs4401(24.0, True)
        .rotate((0, 0, 0), (0, 0, 1), 180.0)
        .rotate((0, 0, 0), (1, 0, 0), -90.0)
        .translate((p.PEN_MOTOR_X, -35.5, p.PEN_BELT_Z))
    )
    hw["HW_NEMA17_Theta"] = (m_theta, (0.12, 0.12, 0.14, 1.0))
    hw["HW_NEMA17_R"] = (m_r, (0.12, 0.12, 0.14, 1.0))
    hw["HW_NEMA17_Pen"] = (m_pen, (0.12, 0.12, 0.14, 1.0))

    # Real OpenBuilds 20x20 V-Slot profile (6.2 mm center slot + 45-deg V-flanks matching 24 mm Solid V-Wheel!)
    vslot_bar = cq.Workplane("XY").workplane(offset=p.VSLOT_BOT_Z).center(0.0, p.VSLOT_OFFSET_Y).rect(p.VSLOT_LEN, p.VSLOT_W).extrude(p.VSLOT_W)
    vg_pos = (
        cq.Workplane("YZ").workplane(offset=-p.VSLOT_LEN / 2.0 - 0.5)
        .polyline([(p.VSLOT_OFFSET_Y + 10.5, p.VWHEEL_Z_CENTER + 6.0),
                   (p.VSLOT_OFFSET_Y + 5.0,  p.VWHEEL_Z_CENTER + 3.0),
                   (p.VSLOT_OFFSET_Y + 5.0,  p.VWHEEL_Z_CENTER - 3.0),
                   (p.VSLOT_OFFSET_Y + 10.5, p.VWHEEL_Z_CENTER - 6.0)])
        .close().extrude(p.VSLOT_LEN + 1.0)
    )
    vg_neg = (
        cq.Workplane("YZ").workplane(offset=-p.VSLOT_LEN / 2.0 - 0.5)
        .polyline([(p.VSLOT_OFFSET_Y - 10.5, p.VWHEEL_Z_CENTER + 6.0),
                   (p.VSLOT_OFFSET_Y - 5.0,  p.VWHEEL_Z_CENTER + 3.0),
                   (p.VSLOT_OFFSET_Y - 5.0,  p.VWHEEL_Z_CENTER - 3.0),
                   (p.VSLOT_OFFSET_Y - 10.5, p.VWHEEL_Z_CENTER - 6.0)])
        .close().extrude(p.VSLOT_LEN + 1.0)
    )
    hw["HW_VSlot_20x20"] = (vslot_bar.cut(vg_pos).cut(vg_neg), (0.75, 0.76, 0.80, 1.0))
    r1 = cq.Workplane("YZ").workplane(offset=-p.PEN_ROD_LEN / 2.0).center(p.PEN_ROD_Y, p.PEN_ROD_Z_LO).circle(p.PEN_ROD_D / 2.0).extrude(p.PEN_ROD_LEN)
    r2 = cq.Workplane("YZ").workplane(offset=-p.PEN_ROD_LEN / 2.0).center(p.PEN_ROD_Y, p.PEN_ROD_Z_HI).circle(p.PEN_ROD_D / 2.0).extrude(p.PEN_ROD_LEN)
    hw["HW_Pen_Rods_8mm"] = (r1.union(r2), (0.82, 0.84, 0.86, 1.0))

    z_r1 = cq.Workplane("XY").workplane(offset=25.0).center(-p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y).circle(p.PEN_Z_ROD_D / 2.0).extrude(p.PEN_Z_ROD_LEN)
    z_r2 = cq.Workplane("XY").workplane(offset=25.0).center(p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y).circle(p.PEN_Z_ROD_D / 2.0).extrude(p.PEN_Z_ROD_LEN)
    hw["HW_Pen_Z_Rods_3mm"] = (z_r1.union(z_r2), (0.82, 0.84, 0.86, 1.0))

    hw["HW_Coaxial_Shaft"] = (
        cq.Workplane("XY").workplane(offset=-96.0).circle(4.0).extrude(80.0),  # Z=-96..-16
        (0.82, 0.84, 0.86, 1.0),
    )

    # Pulleys split into coaxial lower drive vs upper sand gantry (cleaner animation & audit!)
    p_th_16 = build_gt2_pulley_ring(16, 5.0, belt_h=6.5, flange_h=1.25, z_bot=-49.5).translate((*p.MOTOR_THETA_XY, 0))
    p_r_16 = build_gt2_pulley_ring(16, 5.0, belt_h=7.0, flange_h=1.5, z_bot=-74.0).translate((*p.MOTOR_R_XY, 0))
    p_r_60 = build_gt2_pulley_ring(60, 8.0, belt_h=7.0, flange_h=1.5, z_bot=-74.0)
    p_s_20 = build_gt2_pulley_ring(20, 8.0, belt_h=7.0, flange_h=1.5, z_bot=-25.0)
    p_s_ip = build_gt2_pulley_ring(20, 5.0, belt_h=7.0, flange_h=1.5, z_bot=-25.0).translate((p.SAND_R_IDLER_X, p.SAND_R_IDLER_Y, 0))
    p_s_in = build_gt2_pulley_ring(20, 5.0, belt_h=7.0, flange_h=1.5, z_bot=-25.0).translate((-p.SAND_R_IDLER_X, p.SAND_R_IDLER_Y, 0))
    p_op = cq.Workplane("XY").workplane(offset=-24.5).center(p.SAND_OMG_X, p.SAND_OMG_Y).circle(p.SAND_OMG_R).circle(2.5).extrude(9.0)
    p_on = cq.Workplane("XY").workplane(offset=-24.5).center(-p.SAND_OMG_X, p.SAND_OMG_Y).circle(p.SAND_OMG_R).circle(2.5).extrude(9.0)
    hw["HW_Pulleys_Coaxial"] = (p_th_16.union(p_r_16).union(p_r_60), (0.78, 0.78, 0.82, 1.0))
    hw["HW_Pulleys_Sand"] = (p_s_20.union(p_s_ip).union(p_s_in).union(p_op).union(p_on), (0.78, 0.78, 0.82, 1.0))

    p_pen_16 = build_gt2_pulley_ring(16, 5.0, belt_h=7.0, flange_h=1.5, z_bot=-5.0).rotate((0, 0, 0), (1, 0, 0), -90.0).translate((p.PEN_MOTOR_X, p.PEN_ROD_Y, p.PEN_BELT_Z))
    p_pen_id = build_gt2_pulley_ring(20, 5.0, belt_h=7.0, flange_h=1.5, z_bot=-5.0).rotate((0, 0, 0), (1, 0, 0), -90.0).translate((p.PEN_IDLER_X, p.PEN_ROD_Y, p.PEN_BELT_Z))
    hw["HW_Bridge_Pulleys"] = (p_pen_16.union(p_pen_id), (0.78, 0.78, 0.82, 1.0))

    # 8x 608ZZ bearings (split into groups for crystal-clear auditing!)
    b608 = build_bearing_608zz()
    b_coax = b608.translate((0, 0, -86.5)).union(b608.translate((0, 0, -54.5)))
    b_ctr = None
    for ang in p.THETA_CENTER_B_ANGLES:
        rx, ry = polar_xy(p.THETA_CENTER_B_R, ang)
        bi = b608.translate((rx, ry, -36.0))  # Z=-39.5..-32.5 inside open pockets!
        b_ctr = bi if b_ctr is None else b_ctr.union(bi)
    b_per = None
    for ang in [30.0, 150.0, 270.0]:
        rx, ry = polar_xy(p.THETA_ROLLER_R, ang)
        bi = b608.rotate((0, 0, 0), (0, 1, 0), 90.0).rotate((0, 0, 0), (0, 0, 1), ang).translate((rx, ry, -51.0))
        b_per = bi if b_per is None else b_per.union(bi)
    hw["HW_608ZZ_Coaxial"] = (b_coax, (0.65, 0.68, 0.72, 1.0))
    hw["HW_608ZZ_Center"] = (b_ctr, (0.65, 0.68, 0.72, 1.0))
    hw["HW_608ZZ_Perimeter"] = (b_per, (0.65, 0.68, 0.72, 1.0))

    # 4x POM V-wheels at exact +-19.85 mm spacing!
    vw = build_pom_v_wheel()
    vws = None
    for wx in [-14.0, 14.0]:
        for wy in [-p.VWHEEL_OFFSET_Y, p.VWHEEL_OFFSET_Y]:
            wi = vw.translate((wx, p.VSLOT_OFFSET_Y + wy, p.VWHEEL_Z_CENTER))
            vws = wi if vws is None else vws.union(wi)
    hw["HW_POM_VWheels"] = (vws, (0.15, 0.15, 0.15, 1.0))

    # 4x LM8UU linear bearings
    lm8 = build_lm8uu()
    hw["HW_LM8UU"] = (
        lm8.translate((-13.0, p.PEN_ROD_Y, p.PEN_ROD_Z_LO))
        .union(lm8.translate((13.0, p.PEN_ROD_Y, p.PEN_ROD_Z_LO)))
        .union(lm8.translate((-13.0, p.PEN_ROD_Y, p.PEN_ROD_Z_HI)))
        .union(lm8.translate((13.0, p.PEN_ROD_Y, p.PEN_ROD_Z_HI))),
        (0.65, 0.68, 0.72, 1.0),
    )

    # 4x LM3UU linear bearings on Z-sled 3 mm rods!
    lm3 = build_lm3uu()
    hw["HW_LM3UU"] = (
        lm3.translate((-p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y, 38.0))
        .union(lm3.translate((p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y, 38.0)))
        .union(lm3.translate((-p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y, 62.0)))
        .union(lm3.translate((p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y, 62.0))),
        (0.65, 0.68, 0.72, 1.0),
    )

    # GT2 Belts
    b_th = _hw_belt_loop_xy(0, 0, 19.1, *p.MOTOR_THETA_XY, 5.1, z_bot=-48.0, h=5.8)
    b_rr = _hw_belt_loop_xy(0, 0, 19.1, *p.MOTOR_R_XY, 5.1, z_bot=-72.0, h=6.0)
    b_sn = _hw_belt_loop_xy(-p.SAND_R_IDLER_X, p.SAND_R_IDLER_Y, 6.37, p.SAND_R_IDLER_X, p.SAND_R_IDLER_Y, 6.37, z_bot=-23.5, h=6.0)
    hw["HW_Belt_Theta"] = (b_th, (0.08, 0.08, 0.09, 1.0))
    hw["HW_Belt_R"] = (b_rr, (0.08, 0.08, 0.09, 1.0))
    hw["HW_Belt_Sand"] = (b_sn, (0.08, 0.08, 0.09, 1.0))
    hw["HW_Belt_Pen"] = (_hw_belt_pen(), (0.08, 0.08, 0.09, 1.0))

    # Acrylic Sand Disc
    hw["HW_Acrylic_Disc"] = (
        cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z).circle(p.SAND_DISH_ACRYLIC_D / 2.0).extrude(p.SAND_DISH_ACRYLIC_T),
        (0.70, 0.88, 0.95, 0.40),
    )

    # Real MG90S 3MF servo oriented to (CAM_X, CAM_SPLINE_Y, CAM_Z)
    mg90_path = os.path.join(os.path.dirname(__file__), "ref_models", "mg90s", "mg90s.3mf")
    m_mg90 = trimesh.load(mg90_path, force="mesh")
    m_mg90.apply_translation(-m_mg90.bounds[0])
    m_mg90.apply_translation([-11.10, -32.40, -6.10])
    rot_180 = np.diag([-1.0, -1.0, 1.0, 1.0])
    m_mg90.apply_transform(rot_180)
    m_mg90.apply_translation([p.CAM_X, p.CAM_SPLINE_Y, p.CAM_Z])
    m_mg90.export(os.path.join(STL_DIR, "_HW_Z_Servo.stl"))
    hw["HW_Z_Servo"] = (
        cq.Workplane("XZ").workplane(offset=-41.4).center(p.CAM_X - 5.4, p.CAM_Z).rect(23.0, 12.2).extrude(22.4),
        (0.10, 0.30, 0.70, 1.0),
    )

    # Carrier PCB STEP (144 x 86 mm) at PCB_TX = (-72, 145, -116.0)
    pcb_step_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), "dual_mode_polar_plotter_pcb", "PolarPlotter_Carrier.step")
    hw["HW_Carrier_PCB"] = (
        cq.importers.importStep(pcb_step_path).translate(p.PCB_TX),
        (0.12, 0.42, 0.22, 1.0),
    )
    return hw


def _render_matplotlib_preview(stl_meshes, hide_set, elev, azim, title, filename):
    """Lightweight fallback preview renderer when pyrender/OpenGL isn't installed."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(10, 8), dpi=120)
    ax = fig.add_subplot(111, projection="3d")
    xs, ys, zs = [], [], []
    for name, (mesh, rgba) in stl_meshes.items():
        if name in hide_set or name in ("30_Splice_Strap_M3", "31_Fit_Test_Coupon"):
            continue
        # Subsample very dense meshes for snappy preview plotting
        faces = mesh.faces
        if len(faces) > 1600:
            idx = np.linspace(0, len(faces) - 1, 1600, dtype=int)
            faces = faces[idx]
        tris = mesh.vertices[faces]
        coll = Poly3DCollection(tris, facecolor=rgba[:3], alpha=min(0.95, rgba[3]), edgecolor="none", linewidths=0)
        ax.add_collection3d(coll)
        xs.extend([mesh.bounds[0][0], mesh.bounds[1][0]])
        ys.extend([mesh.bounds[0][1], mesh.bounds[1][1]])
        zs.extend([mesh.bounds[0][2], mesh.bounds[1][2]])
    if xs:
        cx, cy, cz = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, (min(zs) + max(zs)) / 2
        span = max(max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)) / 2.0 * 1.02
        ax.set_xlim(cx - span, cx + span)
        ax.set_ylim(cy - span, cy + span)
        ax.set_zlim(cz - span, cz + span)
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title)
    ax.set_axis_off()
    fig.tight_layout()
    out_p = os.path.join(OUT_DIR, filename)
    fig.savefig(out_p, facecolor="#f4f5f7")
    plt.close(fig)
    print(f"Rendered -> {out_p}")


def main():
    _clean_old_exports()
    print("=== Building V2 Printed Parts (256x256 mm build plate) ===")
    printed = build_all_parts()
    assy = cq.Assembly(name="DualMode_PolarPlotter_V2")
    stl_meshes = {}

    for name, (solid, rgba, print_rot) in printed.items():
        step_p = os.path.join(STEP_DIR, f"{name}.step")
        stl_p = os.path.join(STL_DIR, f"{name}.stl")
        # Export assembled STEP + STL for assembly viewer / reference, AND flat-oriented STL for printing!
        cq.exporters.export(solid, step_p)
        print_solid = _orient_and_ground(solid, print_rot)
        cq.exporters.export(print_solid, stl_p, tolerance=0.05, angularTolerance=0.1)
        # Also export assembled-position mesh for collision audit
        assy_stl = os.path.join(STL_DIR, f"_ASM_{name}.stl")
        cq.exporters.export(solid, assy_stl, tolerance=0.05, angularTolerance=0.1)

        if name not in ("30_Splice_Strap_M3", "31_Fit_Test_Coupon"):
            assy.add(solid, name=name, color=cq.Color(*rgba))
        m_print = trimesh.load(stl_p, force="mesh")
        m_asm = trimesh.load(assy_stl, force="mesh")
        stl_meshes[name] = (m_asm, rgba)
        dims = m_print.extents
        comps = len(m_print.split(only_watertight=False))
        fit = "OK<=248" if max(dims[0], dims[1]) <= p.BED_SAFE_LIMIT and dims[2] <= p.BED_MAX_Z else ("TIGHT<=256" if max(dims[0], dims[1]) <= 256 else "TOO BIG!")
        wt = "WT" if m_print.is_watertight else "NON-WT!"
        print(f"  [{wt:7s}] {name:26s} | Comps={comps} | Print {dims[0]:5.1f}x{dims[1]:5.1f}x{dims[2]:5.1f} | {fit}")

    print("\n=== Placing 36x Unified M3 Splice Straps (Assembly + Audit only) ===")
    placed_straps = build_placed_straps()
    for name, (solid, rgba) in placed_straps.items():
        assy.add(solid, name=name, color=cq.Color(*rgba))
        assy_stl = os.path.join(STL_DIR, f"_ASM_{name}.stl")
        cq.exporters.export(solid, assy_stl, tolerance=0.05, angularTolerance=0.1)
        stl_meshes[name] = (trimesh.load(assy_stl, force="mesh"), rgba)
    print(f"  Placed {len(placed_straps)} straps (12 Bottom @ Z=-130..-128, 12 Theta @ Z=-42..-40, 12 Platter @ Z=+0.4..+2.4)")

    print("\n=== Building Hardware Reference Models ===")
    hw = build_hardware_parts()
    for name, (solid, rgba) in hw.items():
        assy.add(solid, name=name, color=cq.Color(*rgba))
        tmp_stl = os.path.join(STL_DIR, f"_{name}.stl")
        if name == "HW_Z_Servo":
            stl_meshes[name] = (trimesh.load(tmp_stl, force="mesh"), rgba)
        else:
            cq.exporters.export(solid, tmp_stl, tolerance=0.08, angularTolerance=0.2)
            stl_meshes[name] = (trimesh.load(tmp_stl, force="mesh"), rgba)
        print(f"  [HW] {name}")

    assy_step = os.path.join(OUT_DIR, "DualMode_PolarPlotter_Assembly.step")
    assy.save(assy_step)
    print(f"\nExported Assembly STEP -> {assy_step}")

    # Render multi-angle previews (matplotlib 3D works headless everywhere!)
    try:
        hide_plotter = {"15_Sand_Dish_Rim_Q0", "15_Sand_Dish_Rim_Q1", "15_Sand_Dish_Rim_Q2", "15_Sand_Dish_Rim_Q3", "HW_Acrylic_Disc"}
        hide_sand = {
            "16_Coaster_Hub_Plate", "17_Coaster_Platter_Q0", "17_Coaster_Platter_Q1", "17_Coaster_Platter_Q2", "17_Coaster_Platter_Q3",
            "18_Platter_Leg_0", "18_Platter_Leg_1", "18_Platter_Leg_2", "19_Coaster_Flush_Plug",
            "23_Bridge_Drive_Tower", "24_Bridge_Idler_Tower", "25_Pen_Carriage", "26_Pen_Belt_Clamp",
            "27_Pen_Sled", "28_Pen_Spiral_Cam", "HW_Pen_Rods_8mm", "HW_Pen_Z_Rods_3mm", "HW_NEMA17_Pen",
            "HW_Z_Servo", "HW_LM8UU", "HW_LM3UU", "HW_Belt_Pen", "HW_Bridge_Pulleys",
        }
        hide_coax = hide_sand | hide_plotter | {
            "02_Base_Upper_Bezel_Q0", "02_Base_Upper_Bezel_Q1", "02_Base_Upper_Bezel_Q2", "02_Base_Upper_Bezel_Q3",
            "08_Theta_Hub_Plate", "09_Theta_Carrier_Q0", "09_Theta_Carrier_Q1", "09_Theta_Carrier_Q2", "09_Theta_Carrier_Q3",
            "10_Theta_Bearing_Cap", "11_Magnet_Sled", "12_Sand_Belt_Clamp", "13_VSlot_Idler_Pos", "14_VSlot_Idler_Neg",
            "20_PCB_Bay_Cover", "HW_VSlot_20x20", "HW_POM_VWheels",
        }
        _render_matplotlib_preview(stl_meshes, hide_plotter, 28, -45, "V2 Plotter Mode (Full 256mm-Split Assembly)", "preview_plotter_mode.png")
        _render_matplotlib_preview(stl_meshes, hide_sand, 30, -45, "V2 Sand Mode", "preview_sand_mode.png")
        _render_matplotlib_preview(stl_meshes, hide_coax, 34, -40, "V2 Coaxial Drive & Fixed 608ZZ Rollers", "preview_drive.png")
        _render_matplotlib_preview(
            stl_meshes,
            set(stl_meshes.keys()) - {"23_Bridge_Drive_Tower", "24_Bridge_Idler_Tower", "25_Pen_Carriage", "26_Pen_Belt_Clamp", "27_Pen_Sled", "28_Pen_Spiral_Cam", "HW_Pen_Rods_8mm", "HW_Pen_Z_Rods_3mm", "HW_LM8UU", "HW_LM3UU", "HW_Z_Servo", "HW_NEMA17_Pen", "HW_Bridge_Pulleys", "HW_Belt_Pen"},
            22, 35, "V2 Overhead Pen Bridge (LM3UU Z-Stage + Open NEMA 17)", "preview_pen_head.png"
        )
    except Exception as e:
        print(f"Preview render skipped: {e}")


if __name__ == "__main__":
    main()
