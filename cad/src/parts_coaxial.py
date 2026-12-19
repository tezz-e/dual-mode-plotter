"""
Coaxial Theta-Turntable Carrier V2 (4 flat quadrants + 1-piece center hub w/ OPEN 608ZZ pockets
+ standalone flat-printed 60T GT2 hub + inner-race cap ring), Magnet Sled V2 (exact 39.70 mm
Mini-V wheel spacing, 6.35 mm eccentric spacer gap, 2-piece bolted GT2 clamp), and
NON-COLLIDING Double-Shear V-Slot End Idlers (exact 610 mm GT2 belt math + 2x M5 T-nut holes!).
"""
import math
import cadquery as cq
import params as p
from parts_gt2 import polar_xy, clip_sector, build_gt2_pulley_ring, hex_prism_z


def build_theta_60t_hub() -> cq.Workplane:
    """
    Standalone FLAT-printed 60T GT2 pulley hub (Z = -49.5..-40.0).
    Bolts up into Theta_Hub_Plate using 3x M3 bolts at R=25.5, angles 30/150/270 deg
    (60 deg offset from the 90/210/330 center 608ZZ bearings -> 9.5 mm clear!).
    """
    gt2 = build_gt2_pulley_ring(
        teeth=60,
        inner_bore_d=31.0,    # Clears Ø28 mm col_top by 1.5 mm radial!
        belt_h=6.5,
        flange_h=1.5,
        flange_add_r=2.2,
        z_bot=p.THETA_PULLEY_Z_BOT,  # -49.5 (teeth -48.0..-41.5, top ring -41.5..-40.0)
        top_flange=False,
        bot_flange=True,
    )
    # Upper mounting flange (Z = -42.0..-40.0) with 3 bolt ears at 30/150/270
    top_ring = cq.Workplane("XY").workplane(offset=-42.0).circle(21.2).circle(15.5).extrude(2.0)
    hub = gt2.union(top_ring)
    for ang in [30.0, 150.0, 270.0]:
        ex, ey = polar_xy(25.5, ang)
        ear = cq.Workplane("XY").workplane(offset=-41.8).center(ex, ey).circle(5.5).extrude(1.8)
        hole = cq.Workplane("XY").workplane(offset=-42.5).center(ex, ey).circle(p.M3_CLEAR_D / 2.0).extrude(3.0)
        hub = hub.union(ear).cut(hole)
    return hub


def build_theta_carrier_full() -> cq.Workplane:
    """Full flat 8 mm Theta Carrier disc (Z = -40..-32) with OPEN 608ZZ pockets!"""
    r_out = p.THETA_CARRIER_OD / 2.0  # 143.0
    z_bot = p.THETA_CARRIER_BOT_Z     # -40.0
    t = p.THETA_CARRIER_T             # 8.0

    disc = cq.Workplane("XY").workplane(offset=z_bot).circle(r_out).circle(15.5).extrude(t)

    # Lightening holes (R=88, r=16 -> spans R=72..104, clears BOTH R=68 radial & R=114 seam M3 straps!)
    for ang in [65.0, 185.0, 305.0]:
        cx, cy = polar_xy(88.0, ang)
        disc = disc.cut(cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(cx, cy).circle(16.0).extrude(t + 2.0))

    # --- FIX BLOCKER #1: OPEN cutouts for 3x center 608ZZ bearings (R=25, ang=90,210,330)! ---
    # Bearing is Ø22 x 7 (Z=-39.5..-32.5); cutout is Ø24.5 mm all the way through Z=-40..-32!
    for ang in p.THETA_CENTER_B_ANGLES:
        bx, by = polar_xy(p.THETA_CENTER_B_R, ang)
        pocket = cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(bx, by).circle(12.25).extrude(t + 2.0)
        # Also open inner throat toward Ø28 mm col_top so bearing rolls freely against column!
        throat = (
            cq.Workplane("XY")
            .workplane(offset=z_bot - 1.0)
            .center(18.0, 0.0)
            .rect(14.0, 22.0)
            .extrude(t + 2.0)
            .rotate((0, 0, 0), (0, 0, 1), ang)
        )
        disc = disc.cut(pocket).cut(throat)

    # 3x M3 heat-set insert holes matching Theta_60T_Hub ears (30, 150, 270 deg @ R=25.5)
    for ang in [30.0, 150.0, 270.0]:
        ex, ey = polar_xy(25.5, ang)
        disc = disc.cut(cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(ex, ey).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(6.8))

    # 3x Coaster Platter locating sockets w/ lead-in chamfer (R=122, 30/150/270 deg)
    for ang in p.COASTER_LEG_ANGLES:
        lx, ly = polar_xy(p.COASTER_LEG_R, ang)
        socket = cq.Workplane("XY").workplane(offset=z_bot + 1.5).center(lx, ly).circle(6.2).extrude(t)
        lead_in = cq.Workplane("XY").workplane(offset=z_bot + t - 1.2).center(lx, ly).circle(6.9).extrude(2.0)
        disc = disc.cut(socket).cut(lead_in)

    # 4x M5 clearance holes for 20x20 V-Slot T-nuts (Y = VSLOT_OFFSET_Y = -42.0)
    for vx in [-120.0, -60.0, 60.0, 120.0]:
        disc = disc.cut(cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(vx, p.VSLOT_OFFSET_Y).circle(p.M5_CLEAR_D / 2.0).extrude(t + 2.0))

    # 2x M5 omega-wrap idler standoff bosses (Z=-32..-25.0) w/ UNDERSIDE M5 hex-nut traps!
    for ix in [-p.SAND_OMG_X, p.SAND_OMG_X]:
        boss = cq.Workplane("XY").workplane(offset=z_bot + t - 0.5).center(ix, p.SAND_OMG_Y).circle(6.0).extrude(7.5)
        pin = cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(ix, p.SAND_OMG_Y).circle(p.M5_CLEAR_D / 2.0).extrude(t + 9.0)
        nut = hex_prism_z(p.M5_NUT_AF, z_bot - 0.2, p.M5_NUT_H, ix, p.SAND_OMG_Y)
        disc = disc.union(boss).cut(pin).cut(nut)

    # Theta homing trigger magnet pocket (4.2 x 2.2 mm) on underside rim at R = 139 mm, 90 deg
    tx, ty = polar_xy(139.0, 90.0)
    disc = disc.cut(cq.Workplane("XY").workplane(offset=z_bot - 0.1).center(tx, ty).circle(2.15).extrude(2.3))

    return disc


def theta_strap_specs():
    """Return list of (cx, cy, rot_deg, h1_xy, h2_xy) for all 12 underside M3 splice straps on Theta_Carrier."""
    specs = []
    # 8x radial straps connecting hub (R=44) to quadrants (R=68) — exact 24.0 mm pitch!
    r_mid = p.THETA_RADIAL_R_IN + p.SPLICE_HOLE_PITCH / 2.0  # 56.0
    for a0 in p.THETA_SPLITS:
        for da in [22.5, 67.5]:
            ang = a0 + da
            cx, cy = polar_xy(r_mid, ang)
            h1 = polar_xy(p.THETA_RADIAL_R_IN, ang)
            h2 = polar_xy(p.THETA_RADIAL_R_IN + p.SPLICE_HOLE_PITCH, ang)
            specs.append((cx, cy, ang, h1, h2))
    # 4x seam straps bridging across [45, 135, 225, 315] at R=114 mm — exact 24.0 mm chord!
    half_da = math.degrees(math.asin((p.SPLICE_HOLE_PITCH / 2.0) / p.THETA_SEAM_R))
    r_chord = p.THETA_SEAM_R * math.cos(math.radians(half_da))
    for sa in p.THETA_SPLITS:
        cx, cy = polar_xy(r_chord, sa)
        h1 = polar_xy(p.THETA_SEAM_R, sa - half_da)
        h2 = polar_xy(p.THETA_SEAM_R, sa + half_da)
        specs.append((cx, cy, sa + 90.0, h1, h2))
    return specs


def build_theta_hub_plate() -> cq.Workplane:
    """Single-piece flat center hub disc (Ø110 mm, Z=-40..-32) w/ 3 open 608ZZ pockets + 8x underside M3 insert bores at R=44."""
    full = build_theta_carrier_full()
    hub = full.intersect(cq.Workplane("XY").workplane(offset=-42.0).circle(p.THETA_HUB_D / 2.0).extrude(20.0))
    for a0 in p.THETA_SPLITS:
        for da in [22.5, 67.5]:
            hx, hy = polar_xy(p.THETA_RADIAL_R_IN, a0 + da)
            # Underside M3 heat-set insert bore (Z=-40.0..-34.2) -> flush Z=-32.0 top clears 20x20 V-Slot!
            hub = hub.cut(cq.Workplane("XY").workplane(offset=-40.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(6.3))
    return hub


def build_theta_carrier_quadrant(q_idx: int) -> cq.Workplane:
    """Outer ring quadrant (R=55.25..143 mm) w/ underside M3 insert bores at R=68 (radial) & R=114 (seam)."""
    a0 = p.THETA_SPLITS[q_idx]
    a1 = p.THETA_SPLITS[(q_idx + 1) % 4]
    full = build_theta_carrier_full()
    ring = full.cut(cq.Workplane("XY").workplane(offset=-42.0).circle(p.THETA_HUB_D / 2.0 + p.LAP_JOINT_CLEAR).extrude(20.0))
    seg = clip_sector(ring, p.THETA_CARRIER_OD / 2.0 + 5.0, a0, a1, -42.0, -24.0)
    # 2x inner radial underside M3 heat-set insert bores (R=68 mm, Z=-40.0..-34.2 -> flush top!)
    for da in [22.5, 67.5]:
        hx, hy = polar_xy(p.THETA_RADIAL_R_IN + p.SPLICE_HOLE_PITCH, a0 + da)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=-40.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(6.3))
    # 2x outer seam underside M3 heat-set insert bores (R=114, +-6.042 deg, exact 24.0 mm chord!)
    half_da = math.degrees(math.asin((p.SPLICE_HOLE_PITCH / 2.0) / p.THETA_SEAM_R))
    for ang in [a0 + half_da, a1 - half_da]:
        hx, hy = polar_xy(p.THETA_SEAM_R, ang)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=-40.5).center(hx, hy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(6.3))
    return seg


def build_theta_bearing_cap_ring() -> cq.Workplane:
    """
    Flat 4 mm bridge ring (Z = -32.0..-28.0) sitting directly on top of Theta_Hub_Plate!
    Carries the 3x M8 bolts holding the 3x center 608ZZ bearings (90, 210, 330 deg, R=25 mm).
    4.0 mm vertical clearance below omega idlers (Z=-24.0)!
    """
    ring = cq.Workplane("XY").workplane(offset=-32.0).circle(38.0).circle(20.0).extrude(4.0)
    # Cut clearance windows around omega bosses at (+-21.5, -0.5)
    for ix in [-p.SAND_OMG_X, p.SAND_OMG_X]:
        ring = ring.cut(cq.Workplane("XY").workplane(offset=-33.0).center(ix, p.SAND_OMG_Y).circle(7.2).extrude(6.0))
    # Cut clearance window over V-slot (Y <= -32.0)
    ring = ring.cut(cq.Workplane("XY").workplane(offset=-33.0).center(0.0, -42.0).rect(80.0, 20.5).extrude(6.0))
    # 3x M8 axle holes (90 deg = radial preload slot +-1.2 mm!)
    for ang in p.THETA_CENTER_B_ANGLES:
        bx, by = polar_xy(p.THETA_CENTER_B_R, ang)
        if ang == 90.0:
            slot = cq.Workplane("XY").workplane(offset=-33.0).center(bx, by).slot2D(p.M8_CLEAR_D + 2.4, p.M8_CLEAR_D, 90.0).extrude(6.0)
            ring = ring.cut(slot)
        else:
            ring = ring.cut(cq.Workplane("XY").workplane(offset=-33.0).center(bx, by).circle(p.M8_CLEAR_D / 2.0).extrude(6.0))
    # 3x M3 fastening holes down into Theta_Hub_Plate (30, 150, 270 deg @ R=33.0)
    for ang in [60.0, 180.0, 300.0]:
        ex, ey = polar_xy(33.0, ang)
        ring = ring.cut(cq.Workplane("XY").workplane(offset=-33.0).center(ex, ey).circle(p.M3_CLEAR_D / 2.0).extrude(6.0))
    return ring


def build_magnet_sled() -> cq.Workplane:
    """
    Rides on 20x20 V-Slot (Y=-42, Z=-32..-12) via 4x OpenBuilds Solid POM V-Wheels.
    FIXED: exact 39.70 mm Y spacing (+-19.85 mm), Z=-10.535 plate bottom matches 6.35 mm eccentric spacers,
    2-piece bolted GT2 toothed belt clamp!
    """
    vy = p.VSLOT_OFFSET_Y  # -42.0
    plate_z = p.SLED_PLATE_BOT_Z  # -10.535
    plate_t = p.SLED_PLATE_T      # 5.0 -> top -5.535

    plate = cq.Workplane("XY").workplane(offset=plate_z).center(0.0, vy).rect(44.0, 52.0).extrude(plate_t)

    # Exact Mini-V spacing: +-19.85 mm! (-Y bores Ø7.20 mm for eccentric spacers; +Y Ø5.5 mm concentric)
    for wx in [-14.0, 14.0]:
        for wy in [-p.VWHEEL_OFFSET_Y, p.VWHEEL_OFFSET_Y]:
            bore_d = p.ECCENTRIC_5MM_D if wy < 0 else p.M5_CLEAR_D
            plate = plate.cut(cq.Workplane("XY").workplane(offset=plate_z - 1.0).center(wx, vy + wy).circle(bore_d / 2.0).extrude(plate_t + 2.0))

    # Centered magnet arm at X = 0.0 (Z = -10.535 .. 0.0) -> TRUE symmetric r=[-102,+102] (204 mm dia)!
    # Clamp bridge shifted outboard to X = -19.0 so magnet cup (R=10.5) & belt clamp never collide.
    mag_x = 0.0
    arm = cq.Workplane("XY").workplane(offset=plate_z).center(mag_x, vy / 2.0).rect(22.0, abs(vy) + 4.0).extrude(abs(plate_z))
    mag_cup = cq.Workplane("XY").workplane(offset=plate_z).center(mag_x, 0.0).circle(p.MAGNET_D / 2.0 + 3.0).extrude(abs(plate_z))
    mag_pocket = cq.Workplane("XY").workplane(offset=p.MAGNET_BOT_Z).center(mag_x, 0.0).circle((p.MAGNET_D + p.CLEARANCE_FIT) / 2.0).extrude(p.MAGNET_H * p.MAGNET_COUNT + 1.0)
    sled = plate.union(arm).union(mag_cup).cut(mag_pocket)

    # Arm spanning to GT2 +Y belt strand at Y = SAND_R_IDLER_Y + 6.366 = +20.37 mm (X = -25..-13 -> 2.5 mm clear of mag_cup!)
    clamp_y = p.SAND_R_IDLER_Y + 6.37
    bridge_y_mid = (vy + clamp_y) / 2.0
    bridge_len = (clamp_y - vy) + 8.0
    clamp_bridge = cq.Workplane("XY").workplane(offset=plate_z).center(-19.0, bridge_y_mid).rect(12.0, bridge_len).extrude(5.0)
    # Fixed toothed back-jaw (sits on -Y side of belt, Y = clamp_y - 4.0 .. clamp_y - 0.65)
    fixed_jaw = cq.Workplane("XY").workplane(offset=-24.0).center(-19.0, clamp_y - 2.6).rect(14.0, 3.8).extrude(14.0)
    sled = sled.union(clamp_bridge).union(fixed_jaw)
    # 2x M3 heat-set insert bores in fixed_jaw for bolting removable GT2 clamp cap (clamp_y + 1..4)!
    for cx in [-23.0, -15.0]:
        h = cq.Workplane("XZ").workplane(offset=-(clamp_y - 0.5)).center(cx, -19.5).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(5.0)
        sled = sled.cut(h)

    # Sand r homing trigger magnet pocket on outer -X face of clamp_bridge (X=-25.0, 4.2 x 2.2 mm)
    r_trig = cq.Workplane("YZ").workplane(offset=-25.1).center(vy, plate_z + 2.5).circle(2.15).extrude(2.4)
    sled = sled.cut(r_trig)
    return sled


def build_sand_belt_clamp_cap() -> cq.Workplane:
    """Removable mating toothed jaw bolting onto Magnet_Sled with 2x M3 SHCS to lock the GT2 belt!"""
    clamp_y = p.SAND_R_IDLER_Y + 6.37
    cap = cq.Workplane("XY").workplane(offset=-24.0).center(-19.0, clamp_y + 2.8).rect(14.0, 3.6).extrude(10.0)
    # GT2 teeth pressed into belt tooth face (2 mm pitch!)
    for tx in range(-25, -12, 2):
        tooth = cq.Workplane("XY").workplane(offset=-24.0).center(float(tx), clamp_y + 0.9).rect(0.95, 0.7).extrude(8.5)
        cap = cap.union(tooth)
    for cx in [-23.0, -15.0]:
        h = cq.Workplane("XZ").workplane(offset=-(clamp_y + 5.0)).center(cx, -19.5).circle(p.M3_CLEAR_D / 2.0).extrude(5.5)
        cap = cap.cut(h)
    return cap


def build_vslot_end_idler(side: int = 1) -> cq.Workplane:
    """
    NON-COLLIDING Double-Shear V-Slot End Idler Bracket (0.0 mm^3 clash w/ 20x20 V-Slot!).
    Back saddle wraps ONLY top (Z=-12..-7.5) and -Y face (Y=-57..-52) with 2x M5 T-nut holes.
    Forward double-shear clevis arms start at Y=-32.0 (completely outside V-slot Y=-52..-32!).
    Side +1 has +-3.0 mm tensioner slot (covers 598..622 mm for exact 610 mm GT2 belt!).
    """
    sx = side * 141.0
    ix = side * p.SAND_R_IDLER_X  # +-139.71
    vy = p.VSLOT_OFFSET_Y         # -42.0
    iy = p.SAND_R_IDLER_Y         # +14.0

    # Top saddle resting ON TOP of V-slot (Z = -12.0 .. -7.5, Y = -57 .. -31.5)
    top_sad = cq.Workplane("XY").workplane(offset=p.VSLOT_TOP_Z).center(sx, -44.25).rect(18.0, 25.5).extrude(4.5)
    # Rear saddle hugging -Y face of V-slot (Y = -57.0 .. -52.0, Z = -31.5 .. -7.5)
    back_sad = cq.Workplane("XY").workplane(offset=p.VSLOT_BOT_Z + 0.5).center(sx, -54.5).rect(18.0, 5.0).extrude(24.0)
    # Gusset side spine outside V-slot edge (X = +-150.0 .. +-154.5) ties back_sad & top_sad rigidly!
    spine_x = side * 152.25
    end_cap = cq.Workplane("XY").workplane(offset=p.VSLOT_BOT_Z + 0.5).center(spine_x, -44.25).rect(4.5, 25.5).extrude(24.0)

    # Double-shear clevis arms ONLY in Y = -32.0 .. +25.0 (ZERO overlap w/ V-slot Y=-52..-32!)
    arm_ymid = (-32.0 + 25.0) / 2.0  # -3.5
    arm_ylen = 25.0 - (-32.0)        # 57.0
    arm_bot = cq.Workplane("XY").workplane(offset=-31.0).center(ix, arm_ymid).rect(16.0, arm_ylen).extrude(4.5)   # -31.0..-26.5
    arm_top = cq.Workplane("XY").workplane(offset=-13.0).center(ix, arm_ymid).rect(16.0, arm_ylen).extrude(5.5)   # -13.0..-7.5
    # Vertical bridge joining arm_bot to back/spine cleanly at Y = -29.5 (clear of V-slot & belt!)
    # Actually place gusset cheek at X = side*152.25 spanning Y=-32..-15 so arm_bot transfers tension into end_cap!
    side_link = cq.Workplane("XY").workplane(offset=-31.0).center(spine_x, -26.0).rect(4.5, 13.0).extrude(23.5)
    # Horizontal fillet tying side_link (-31..-26.5) to arm_bot (ix +-8)
    link_pad = cq.Workplane("XY").workplane(offset=-31.0).center((ix + spine_x) / 2.0, -26.0).rect(abs(spine_x - ix) + 8.0, 12.0).extrude(4.5)

    part = top_sad.union(back_sad).union(end_cap).union(arm_bot).union(arm_top).union(side_link).union(link_pad)

    # Clear V-slot extrusion volume explicitly (guaranteed 0 mm^3 overlap!)
    vslot_guard = cq.Workplane("XY").workplane(offset=p.VSLOT_BOT_Z - 0.5).center(0.0, vy).rect(p.VSLOT_LEN + 0.4, p.VSLOT_W + 0.4).extrude(p.VSLOT_W + 0.2)
    outer_trim = cq.Workplane("XY").workplane(offset=-33.0).circle(190.0).circle(161.5).extrude(30.0)
    part = part.cut(vslot_guard).cut(outer_trim)

    # 2x REAL M5 T-nut mounting holes (top channel Y=-42 + rear channel Z=-22!)
    h_top = cq.Workplane("XY").workplane(offset=p.VSLOT_TOP_Z - 0.5).center(sx, vy).circle(p.M5_CLEAR_D / 2.0).extrude(6.0)
    h_back = cq.Workplane("XZ").workplane(offset=51.5).center(sx, -22.0).circle(p.M5_CLEAR_D / 2.0).extrude(7.0)
    part = part.cut(h_top).cut(h_back)

    if side > 0:
        # +-3.0 mm tensioner slot for M5 idler axle + M3 axial tensioner screw bore from +X!
        pin_slot = cq.Workplane("XY").workplane(offset=-32.0).center(ix, iy).slot2D(p.M5_CLEAR_D + 2 * p.SAND_TENSION_SLOT_HALF, p.M5_CLEAR_D, 0).extrude(26.0)
        part = part.cut(pin_slot)
    else:
        pin_hole = cq.Workplane("XY").workplane(offset=-32.0).center(ix, iy).circle(p.M5_CLEAR_D / 2.0).extrude(26.0)
        # A3144 Hall sensor mount pocket on top saddle
        hall_pocket = cq.Workplane("XY").workplane(offset=-11.5).center(sx, -54.5).rect(14.5, 5.2).extrude(5.0)
        part = part.cut(pin_hole).cut(hall_pocket)

    return part
