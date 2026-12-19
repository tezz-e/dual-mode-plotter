"""
Removable Beds, Split Service Plates, Splice Straps & Calibration Test Coupon (V2 — all <=256x256!):
  - Sand_Dish_Rim (4x 90-deg arcs w/ stepped overlap tongues)
  - Coaster_Platter (1x Ø140 center hub + 4x flat outer quadrants + 3x bolt-on locating legs;
    raised +1.2 mm above stationary bezel ledge -> ZERO rubbing!)
  - Coaster_Flush_Plug (95 mm adapter plug)
  - PCB_Bay_Cover (162 x 90 x 3 mm dust shield)
  - Base_Bottom_Plate (1x Ø110 Lower_Bearing_Hub + 4x flat 90-deg quadrants + 4x seam splice straps)
  - Seam_Splice_Strap (flat M3 bolted straps joining Theta/Platter/Bottom quadrants)
  - Fit_Test_Coupon (90 x 60 x 10 mm small calibration print!)
"""
import math
import cadquery as cq
import params as p
from parts_gt2 import polar_xy, clip_sector, hex_prism_z


def build_sand_dish_rim_full() -> cq.Workplane:
    r_in = p.SAND_DISH_RIM_ID / 2.0      # 141.0
    r_out = p.SAND_DISH_RIM_OD / 2.0     # 145.75
    r_disc = (p.SAND_DISH_ACRYLIC_D + p.CLEARANCE_FIT) / 2.0  # 144.15

    wall = cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z).circle(r_out).circle(r_in).extrude(p.SAND_DISH_RIM_H)
    rebate = cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z - 0.1).circle(r_disc).circle(r_in - 1.0).extrude(p.SAND_DISH_ACRYLIC_T + 0.2)
    # Pour spout cleanly in Q2/Q3 (-Y, 270 deg)
    spout = cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z + 5.0).center(0.0, -r_out + 2.0).rect(24.0, 14.0).extrude(p.SAND_DISH_RIM_H)
    return wall.cut(rebate).cut(spout)


def build_sand_dish_rim_quadrant(q_idx: int) -> cq.Workplane:
    """90-deg sand dish rim arc (<=146x146 mm). Join seams w/ silicone bead + small clip tabs."""
    a0 = p.DISH_SPLITS[q_idx]
    a1 = p.DISH_SPLITS[(q_idx + 1) % 4]
    seg = clip_sector(build_sand_dish_rim_full(), p.SAND_DISH_RIM_OD / 2.0 + 4.0, a0, a1, p.DISH_BOT_Z - 1.0, p.DISH_BOT_Z + p.SAND_DISH_RIM_H + 1.0)
    # Tiny integral alignment lip on CW end (a0) and recessed socket on CCW end (a1)
    lx, ly = polar_xy((p.SAND_DISH_RIM_ID + p.SAND_DISH_RIM_OD) / 4.0, a0)
    lug = (
        cq.Workplane("XY")
        .workplane(offset=p.DISH_BOT_Z + 6.0)
        .rect(2.0, 4.0)
        .extrude(6.0)
        .translate((p.SAND_DISH_RIM_OD / 2.0 - 2.35, -2.0, 0.0))
        .rotate((0, 0, 0), (0, 0, 1), a0)
    )
    notch = (
        cq.Workplane("XY")
        .workplane(offset=p.DISH_BOT_Z + 5.8)
        .rect(2.6, 4.6)
        .extrude(6.4)
        .translate((p.SAND_DISH_RIM_OD / 2.0 - 2.35, -2.0, 0.0))
        .rotate((0, 0, 0), (0, 0, 1), a1)
    )
    return seg.union(lug).cut(notch)


def build_coaster_platter_full() -> cq.Workplane:
    """Rigid 6 mm platen raised +1.2 mm above bezel ledge (Z=+2.4..+8.4 -> ZERO rubbing!)."""
    r_out = p.COASTER_PLATEN_D / 2.0
    z_bot = p.COASTER_BOT_Z  # +2.40
    t = p.COASTER_PLATEN_T   # 6.0

    platen = cq.Workplane("XY").workplane(offset=z_bot).circle(r_out).extrude(t)
    recess = cq.Workplane("XY").workplane(offset=z_bot + t - p.COASTER_RECESS_DEPTH).circle(p.COASTER_RECESS_D / 2.0).extrude(p.COASTER_RECESS_DEPTH + 0.5)
    notch = cq.Workplane("XY").workplane(offset=z_bot + t - p.COASTER_RECESS_DEPTH).center(p.COASTER_RECESS_D / 2.0, 0.0).circle(10.0).extrude(p.COASTER_RECESS_DEPTH + 0.5)
    platen = platen.cut(recess).cut(notch)

    # 4x paper-clip M3 heat-set bores
    for pang in [45.0, 135.0, 225.0, 315.0]:
        px, py = polar_xy(132.0, pang)
        platen = platen.cut(cq.Workplane("XY").workplane(offset=z_bot + t - 4.0).center(px, py).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(4.5))

    # 3x M3 through-holes (countersunk from top? Flush!) for bolt-on locating legs (R=122, 30/150/270)
    for ang in p.COASTER_LEG_ANGLES:
        lx, ly = polar_xy(p.COASTER_LEG_R, ang)
        platen = platen.cut(cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(lx, ly).circle(p.M3_CLEAR_D / 2.0).extrude(t + 1.0))
        platen = platen.cut(cq.Workplane("XY").workplane(offset=z_bot + t - 2.0).center(lx, ly).circle(p.M3_CB_D / 2.0).extrude(2.5))
    return platen


def _disc_strap_specs(splits, r_rad_in, r_seam):
    """Compute exact (cx, cy, rot_deg, h1_xy, h2_xy) for 8 radial + 4 seam 24.0 mm M3 straps."""
    specs = []
    r_mid = r_rad_in + p.SPLICE_HOLE_PITCH / 2.0
    for a0 in splits:
        for da in [22.5, 67.5]:
            ang = a0 + da
            cx, cy = polar_xy(r_mid, ang)
            specs.append((cx, cy, ang, polar_xy(r_rad_in, ang), polar_xy(r_rad_in + p.SPLICE_HOLE_PITCH, ang)))
    half_da = math.degrees(math.asin((p.SPLICE_HOLE_PITCH / 2.0) / r_seam))
    r_chord = r_seam * math.cos(math.radians(half_da))
    for sa in splits:
        cx, cy = polar_xy(r_chord, sa)
        specs.append((cx, cy, sa + 90.0, polar_xy(r_seam, sa - half_da), polar_xy(r_seam, sa + half_da)))
    return specs


def platter_strap_specs():
    return _disc_strap_specs(p.PLATTER_SPLITS, p.PLATTER_RADIAL_R_IN, p.PLATTER_SEAM_R)


def bottom_strap_specs():
    return _disc_strap_specs(p.BOTTOM_SPLITS, p.BOTTOM_RADIAL_R_IN, p.BOTTOM_SEAM_R)


def build_coaster_hub_plate() -> cq.Workplane:
    """Single-piece Ø140 mm center platen disc (seamless 95 mm recess + 8x M3 inner strap holes at R=59!)."""
    full = build_coaster_platter_full()
    hub = full.intersect(cq.Workplane("XY").workplane(offset=p.COASTER_BOT_Z - 1.0).circle(p.COASTER_HUB_D / 2.0).extrude(p.COASTER_PLATEN_T + 2.0))
    for a0 in p.PLATTER_SPLITS:
        for da in [22.5, 67.5]:
            hx, hy = polar_xy(p.PLATTER_RADIAL_R_IN, a0 + da)
            hub = hub.cut(cq.Workplane("XY").workplane(offset=p.COASTER_BOT_Z - 0.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(5.2))
    return hub


def build_coaster_platter_quadrant(q_idx: int) -> cq.Workplane:
    """Outer flat quadrant (R=70.25..144 mm) w/ matching radial (R=83) & seam (R=108, +-6.379 deg) M3 holes!"""
    a0 = p.PLATTER_SPLITS[q_idx]
    a1 = p.PLATTER_SPLITS[(q_idx + 1) % 4]
    full = build_coaster_platter_full()
    ring = full.cut(cq.Workplane("XY").workplane(offset=p.COASTER_BOT_Z - 1.0).circle(p.COASTER_HUB_D / 2.0 + p.LAP_JOINT_CLEAR).extrude(p.COASTER_PLATEN_T + 2.0))
    seg = clip_sector(ring, p.COASTER_PLATEN_D / 2.0 + 4.0, a0, a1, p.COASTER_BOT_Z - 1.0, p.COASTER_TOP_Z + 1.0)
    for da in [22.5, 67.5]:
        hx, hy = polar_xy(p.PLATTER_RADIAL_R_IN + p.SPLICE_HOLE_PITCH, a0 + da)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=p.COASTER_BOT_Z - 0.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(5.2))
    half_da = math.degrees(math.asin((p.SPLICE_HOLE_PITCH / 2.0) / p.PLATTER_SEAM_R))
    for ang in [a0 + half_da, a1 - half_da]:
        hx, hy = polar_xy(p.PLATTER_SEAM_R, ang)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=p.COASTER_BOT_Z - 0.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(5.2))
    return seg


def build_platter_locating_leg(ang_deg: float = 0.0) -> cq.Workplane:
    """
    Standalone bolt-on locating leg (prints cleanly flat/vertical w/ zero supports!).
    Connects Coaster_Platter bottom (Z=+2.40) to Theta_Carrier socket (Z=-38.0..-32.0).
    """
    z_top = p.COASTER_BOT_Z            # +2.40
    z_tip = p.THETA_CARRIER_BOT_Z + 2.5  # -37.50 (0.5 mm clear of socket floor -38.5!)
    h_total = z_top - z_tip            # 39.90 mm
    lx, ly = polar_xy(p.COASTER_LEG_R, ang_deg)

    shaft = cq.Workplane("XY").workplane(offset=z_tip + 1.6).center(0.0, 0.0).circle(5.85).extrude(h_total - 1.6)
    tip = (
        cq.Workplane("XY")
        .workplane(offset=z_tip)
        .circle(4.8)
        .workplane(offset=1.7)
        .circle(5.85)
        .loft()
    )
    collar = cq.Workplane("XY").workplane(offset=z_top - 4.0).circle(10.0).extrude(4.0)
    leg = shaft.union(tip).union(collar)
    # Top M3 heat-set insert bore (clamps cleanly to Coaster_Platter via M3 SHCS from top!)
    ins = cq.Workplane("XY").workplane(offset=z_top - 7.5).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
    return leg.cut(ins).translate((lx, ly, 0.0))


def build_coaster_flush_plug() -> cq.Workplane:
    return (
        cq.Workplane("XY")
        .workplane(offset=p.COASTER_TOP_Z - p.COASTER_RECESS_DEPTH)
        .circle((p.COASTER_RECESS_D - 0.5) / 2.0)
        .extrude(p.COASTER_RECESS_DEPTH)
    )


def build_pcb_bay_cover() -> cq.Workplane:
    """Dust-seal shield sitting atop 4x corner pillars (Z = -84..-81 mm) over 144x86 mm PCB."""
    lid = cq.Workplane("XY").workplane(offset=p.PCB_COVER_Z_BOT).center(0.0, 96.0).rect(162.0, 90.0).extrude(p.PCB_COVER_T)
    for sx in [-77.0, 77.0]:
        for sy in [56.0, 136.0]:
            lid = lid.cut(cq.Workplane("XY").workplane(offset=p.PCB_COVER_Z_BOT - 0.5).center(sx, sy).circle(p.M3_CLEAR_D / 2.0).extrude(4.0))
    # Generous rear/front wire exit slots
    wire_slot = cq.Workplane("XY").workplane(offset=p.PCB_COVER_Z_BOT - 0.5).center(0.0, 54.0).rect(48.0, 8.0).extrude(4.0)
    return lid.cut(wire_slot)


def build_base_bottom_plate_full() -> cq.Workplane:
    """Full Base Bottom Plate (Z=-134..-130 mm) w/ PCB standoffs, dust pillars & lower 608ZZ pedestal."""
    r_out = p.BASE_R_OUT
    z_top = p.BASE_BOT_Z + p.BASE_BOT_T  # -130.0

    plate = cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z).circle(r_out).extrude(p.BASE_BOT_T)
    # 7x M3 perimeter bolts matching Base_Lower bottom flange
    for ang in [0.0, 30.0, 150.0, 180.0, 215.0, 270.0, 325.0]:
        bx, by = polar_xy(157.5, ang)
        plate = plate.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 0.5).center(bx, by).circle(p.M3_CLEAR_D / 2.0).extrude(p.BASE_BOT_T + 1.0))

    # Bottom cooling intake vents directly under PCB & TMC2208 drivers
    for sx in [-45.0, -15.0, 15.0, 45.0]:
        plate = plate.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 0.5).center(sx, 95.0).rect(8.0, 34.0).extrude(p.BASE_BOT_T + 1.0))

    # 4x PCB M3 standoffs (14.0 mm tall -> PCB bottom Z = -116.0, 5.8 mm clear above floor!)
    for sx, sy in p.PCB_STANDOFF_XY:
        boss = cq.Workplane("XY").workplane(offset=z_top).center(sx, sy).circle(5.2).extrude(14.0)
        bore = cq.Workplane("XY").workplane(offset=z_top + 6.5).center(sx, sy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
        plate = plate.union(boss).cut(bore)

    # 4x Dust-cover pillars outside PCB (X=+-77, Y=56 & 136 -> top Z=-84)
    for sx in [-77.0, 77.0]:
        for sy in [56.0, 136.0]:
            pil = cq.Workplane("XY").workplane(offset=z_top).center(sx, sy).circle(4.75).extrude(46.0)
            pil_hole = cq.Workplane("XY").workplane(offset=z_top + 38.0).center(sx, sy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(9.0)
            plate = plate.union(pil).cut(pil_hole)

    # Central lower 608ZZ pedestal (Z=-130..-80, seat -90..-83 w/ 0.6 mm lead-in!)
    col_bot = cq.Workplane("XY").workplane(offset=z_top).circle(16.0).extrude(50.0)
    col_bot_bore = cq.Workplane("XY").workplane(offset=-90.0).circle((p.B608_OD + p.PRESS_FIT_608) / 2.0).extrude(12.0)
    col_bot_lead = cq.Workplane("XY").workplane(offset=-81.5).circle((p.B608_OD + p.PRESS_FIT_608) / 2.0 + 0.6).extrude(2.0)
    col_bot_shaft = cq.Workplane("XY").workplane(offset=z_top + 6.0).circle((8.0 + p.ROT_SHAFT_CLEAR_D) / 2.0).extrude(36.0)
    return plate.union(col_bot).cut(col_bot_bore).cut(col_bot_lead).cut(col_bot_shaft)


def build_lower_bearing_hub() -> cq.Workplane:
    """1-piece central hub (Ø110 mm, Z=-134..-130 + col_bot pedestal) w/ 8x M3 inner strap holes at R=44!"""
    full = build_base_bottom_plate_full()
    hub = full.intersect(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 1.0).circle(55.0).extrude(60.0))
    for a0 in p.BOTTOM_SPLITS:
        for da in [22.5, 67.5]:
            hx, hy = polar_xy(p.BOTTOM_RADIAL_R_IN, a0 + da)
            hub = hub.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 0.5).center(hx, hy).circle(p.M3_CLEAR_D / 2.0).extrude(p.BASE_BOT_T + 1.0))
    return hub


def build_base_bottom_plate_quadrant(q_idx: int) -> cq.Workplane:
    """Outer bottom plate quadrant (splits @ [15,105,195,285] -> clears ALL 7 perimeter M3 bolts!)."""
    a0 = p.BOTTOM_SPLITS[q_idx]
    a1 = p.BOTTOM_SPLITS[(q_idx + 1) % 4]
    full = build_base_bottom_plate_full()
    ring = full.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 1.0).circle(55.0 + p.LAP_JOINT_CLEAR).extrude(60.0))
    seg = clip_sector(ring, p.BASE_R_OUT + 5.0, a0, a1, p.BASE_BOT_Z - 1.0, -80.0)
    # 2x inner radial M3 holes at R=68 (exact 24.0 mm pitch from hub R=44!)
    for da in [22.5, 67.5]:
        hx, hy = polar_xy(p.BOTTOM_RADIAL_R_IN + p.SPLICE_HOLE_PITCH, a0 + da)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 0.5).center(hx, hy).circle(p.M3_CLEAR_D / 2.0).extrude(p.BASE_BOT_T + 1.0))
    # 2x outer seam M3 holes at R=138, +-4.988 deg (exact 24.0 mm chord across seam!)
    half_da = math.degrees(math.asin((p.SPLICE_HOLE_PITCH / 2.0) / p.BOTTOM_SEAM_R))
    for ang in [a0 + half_da, a1 - half_da]:
        hx, hy = polar_xy(p.BOTTOM_SEAM_R, ang)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=p.BASE_BOT_Z - 0.5).center(hx, hy).circle(p.M3_CLEAR_D / 2.0).extrude(p.BASE_BOT_T + 1.0))
    return seg


def build_splice_strap(
    length: float = None,
    width: float = None,
    thickness: float = None,
    hole_dx: float = None,
) -> cq.Workplane:
    """Unified flat M3 splice strap (36 x 12 x 2.0 mm, exact 24.0 mm hole-to-hole pitch; print 36x!)."""
    L = p.SPLICE_LEN if length is None else length
    W = p.SPLICE_W if width is None else width
    T = p.SPLICE_T if thickness is None else thickness
    dx = (p.SPLICE_HOLE_PITCH / 2.0) if hole_dx is None else hole_dx
    bar = cq.Workplane("XY").rect(L, W).extrude(T)
    for sx in [-dx, dx]:
        bar = bar.cut(cq.Workplane("XY").workplane(offset=-0.5).center(sx, 0.0).circle(p.M3_CLEAR_D / 2.0).extrude(T + 1.0))
    return bar


def build_fit_test_coupon() -> cq.Workplane:
    """
    Small 96 x 60 x 10 mm FDM calibration coupon (print BEFORE full job!):
    Tests: 608ZZ press bore, LM8UU split bore, LM3UU bore, M3 heat-set insert, M5 hex-nut trap,
    15x5 mm N52 magnet pocket, and 6 mm Maxwell 90-deg V-groove!
    """
    block = cq.Workplane("XY").rect(96.0, 60.0).extrude(10.0)
    # 608ZZ press bore (OD 22.18)
    block = block.cut(cq.Workplane("XY").workplane(offset=2.0).center(-30.0, 12.0).circle((p.B608_OD + p.PRESS_FIT_608) / 2.0).extrude(9.0))
    # LM8UU bore (OD 15.25)
    block = block.cut(cq.Workplane("XY").workplane(offset=1.0).center(0.0, 12.0).circle((p.LM8UU_OD + p.PRESS_FIT_LM8UU) / 2.0).extrude(10.0))
    # 15x5 mm magnet pocket (OD 15.30 x 5.2 deep)
    block = block.cut(cq.Workplane("XY").workplane(offset=4.8).center(30.0, 12.0).circle((p.MAGNET_D + p.CLEARANCE_FIT) / 2.0).extrude(6.0))
    # LM3UU bore (OD 7.20)
    block = block.cut(cq.Workplane("XY").workplane(offset=-0.5).center(-32.0, -16.0).circle((p.LM3UU_OD + p.PRESS_FIT_LM3UU) / 2.0).extrude(11.0))
    # M3 heat-set insert bore (Ø4.10)
    block = block.cut(cq.Workplane("XY").workplane(offset=3.0).center(-14.0, -16.0).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0))
    # M5 clearance + hex nut trap (AF 8.3)
    block = block.cut(cq.Workplane("XY").workplane(offset=-0.5).center(6.0, -16.0).circle(p.M5_CLEAR_D / 2.0).extrude(11.0))
    block = block.cut(hex_prism_z(p.M5_NUT_AF, 5.8, 4.5, 6.0, -16.0))
    # 6 mm Maxwell 90-deg V-groove
    vg = (
        cq.Workplane("YZ")
        .polyline([(-4.5, 0.5), (4.5, 0.5), (0.0, -4.0)])
        .close()
        .extrude(22.0)
        .translate((19.0, -16.0, 10.0))
    )
    block = block.cut(vg)
    return block
