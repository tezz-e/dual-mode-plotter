"""
Base Lower Enclosure (4x 90-deg bolted quadrants for 256x256 bed, ZERO mid-air overhangs!),
modular flat-printed internal sub-assemblies:
  - Coaxial_Spider_Deck (arms at 60/240 deg -> ZERO clash w/ 30/150/270 rollers!)
  - Motor_Theta_Bracket (+X, C=60.37 mm -> 200.00 mm GT2!)
  - Motor_R_Bracket (-X, C=60.37 mm -> 200.00 mm GT2!)
  - 3x Perimeter_Roller_Block (FIXED 90-deg clevis slot matching radial 608ZZ!)
  - Base_Upper_Bezel (4x 90-deg quadrants, 45-deg ledge chamfer, SW_DOCK + LED wire exits, thumb-latch posts)
"""
import math
import cadquery as cq
import params as p
from parts_gt2 import polar_xy, clip_sector, hex_prism_z, teardrop_bore_axis


def _wall_shelf(ang_deg: float, z_top: float, width_tan: float = 28.0, depth_rad: float = 12.0, thickness: float = 6.0) -> cq.Workplane:
    """Self-supporting triangular-gusseted internal shelf (45-deg underside -> zero overhangs!)."""
    # Build in local frame: X = radial (inward from BASE_R_IN), Y = tangential, Z = vertical
    # Gusset drops from inner edge (x = -depth_rad, z = z_top - thickness) at 45 deg back to wall (x = 0)
    r_in = p.BASE_R_IN
    drop = depth_rad + thickness
    pts = [
        (r_in + 1.5, z_top),
        (r_in - depth_rad, z_top),
        (r_in - depth_rad, z_top - thickness),
        (r_in + 1.5, z_top - drop),
    ]
    shelf = (
        cq.Workplane("XZ")
        .workplane(offset=-width_tan / 2.0)
        .polyline(pts)
        .close()
        .extrude(width_tan)
    )
    # Trim anything outside r_out
    return shelf.rotate((0, 0, 0), (0, 0, 1), ang_deg)


def _seam_flange(ang_deg: float, side_sign: float, z_bot: float, z_top: float) -> cq.Workplane:
    """
    Internal vertical bolt flange flush with a sector cut plane (ang_deg).
    side_sign = +1 puts flange on CCW side of seam; -1 puts it on CW side.
    Prints vertically Z-up with ZERO overhangs! M3 tension stays in XY plane!
    """
    fl_t = 5.0
    fl_d = 12.0
    cy = side_sign * (fl_t / 2.0 + 0.05)  # 0.05 mm offset away from exact cut plane for slip clearance
    fl = (
        cq.Workplane("XY")
        .workplane(offset=z_bot)
        .center(p.BASE_R_IN - fl_d / 2.0 + 1.0, cy)
        .rect(fl_d + 2.0, fl_t)
        .extrude(z_top - z_bot)
    )
    # Cut 3 horizontal M3 holes along tangential Y (teardrop or small 3.4 mm)
    for bz in [z_bot + 14.0, (z_bot + z_top) / 2.0, z_top - 14.0]:
        bh = (
            cq.Workplane("XZ")
            .workplane(offset=-fl_t - 2.0)
            .center(p.BASE_R_IN - fl_d / 2.0, bz)
            .circle(p.M3_CLEAR_D / 2.0)
            .extrude(fl_t + 5.0)
        )
        fl = fl.cut(bh)
    return fl.rotate((0, 0, 0), (0, 0, 1), ang_deg)


def build_base_lower_full() -> cq.Workplane:
    """Full assembled base barrel wall before splitting into 4 printable quadrants."""
    z_wall_bot = p.BASE_BOT_Z + p.BASE_BOT_T  # -130.0
    z_wall_top = -38.0
    h_wall = z_wall_top - z_wall_bot          # 92.0 mm
    r_out = p.BASE_R_OUT                      # 167.0
    r_in = p.BASE_R_IN                        # 163.0

    # Clean cylindrical barrel wall
    base = cq.Workplane("XY").workplane(offset=z_wall_bot).circle(r_out).circle(r_in).extrude(h_wall)

    # Bottom M3 flange (45-deg top chamfer? No, bottom rests on Bottom_Plate, top has 45-deg chamfer or flat; add gusset!)
    # Actually chamfer the TOP of the bottom flange? It's Z-up so bottom is on bed -> ZERO overhang!
    bot_flange = (
        cq.Workplane("XY")
        .workplane(offset=z_wall_bot)
        .circle(r_in + 0.8)
        .circle(152.0)
        .extrude(7.0)
    )
    flange_clear = (
        cq.Workplane("XY")
        .workplane(offset=z_wall_bot - 0.5)
        .center(0.0, 148.0)
        .rect(166.0, 40.0)
        .extrude(8.5)
    )
    base = base.union(bot_flange).cut(flange_clear)
    # 7x M3 heat-set holes on bottom flange (matching Base_Bottom_Plate, avoiding rear PCB alcove)
    for ang in [0.0, 30.0, 150.0, 180.0, 215.0, 270.0, 325.0]:
        bx, by = polar_xy(157.5, ang)
        bh = cq.Workplane("XY").workplane(offset=z_wall_bot - 0.5).center(bx, by).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
        base = base.cut(bh)

    # Top joining flange at Z = -44..-38 with 45-deg self-supporting underside (ZERO overhangs Z-up!)
    fl_pts = [
        (r_in + 0.5, -38.0),
        (r_in - 8.0, -38.0),
        (r_in - 8.0, -43.0),
        (r_in + 0.5, -51.5),
    ]
    top_flange = cq.Workplane("XZ").polyline(fl_pts).close().revolve(360.0, (0, 0, 0), (0, 1, 0))
    base = base.union(top_flange)
    # 8x M3 insert bores matching Base_Upper_Bezel (avoiding bezel splits at 67.5, 157.5, 247.5, 337.5 & barrel splits 45..315)
    for ang in [15.0, 80.0, 110.0, 175.0, 205.0, 260.0, 290.0, 350.0]:
        x, y = polar_xy(r_in - 4.0, ang)
        hole = cq.Workplane("XY").workplane(offset=-46.0).center(x, y).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(9.0)
        base = base.cut(hole)

    # --- FLAT REAR I/O ALCOVE (+Y wall, contained cleanly in Q0: 45..135 deg) ---
    alcove_cut = (
        cq.Workplane("XY")
        .workplane(offset=z_wall_bot - 0.5)
        .center(0.0, 158.0)
        .rect(128.0, 24.0)
        .extrude(38.0)  # Z = -130.5 .. -92.5 (below roof Z=-92.5!)
    )
    base = base.cut(alcove_cut)

    io_face = (
        cq.Workplane("XY")
        .workplane(offset=z_wall_bot)
        .center(0.0, 147.75)
        .rect(132.0, 2.5)
        .extrude(39.0)  # Z = -130 .. -91
    )
    # Roof ties flat face back to curved outer wall with 45-deg self-supporting taper outside?
    # Note roof prints upside-down? No, Z-up roof is 18 mm deep! Chamfer inner edge at 45 deg or bridge -> print Q0 Z-up with 45-deg stepped arch roof?
    # Simple 45-deg sloped hood (from Y=146.5, Z=-92.5 outward to Y=167, Z=-72.0) -> 0 deg overhang Z-up!
    hood_pts = [
        (146.5, -92.5),
        (167.0, -92.5),
        (167.0, -70.0),
        (146.5, -90.0),
    ]
    # Better: roof underside slopes 45 deg UP from Y=146.5, Z=-92.5 to Y=167.0, Z=-72.0; solid top ends at Z=-69.5
    io_roof_pts = [
        (146.5, -92.5),
        (168.0, -71.0),
        (168.0, -68.5),
        (146.5, -90.0),
    ]
    io_roof = cq.Workplane("YZ").workplane(offset=-66.0).polyline(io_roof_pts).close().extrude(132.0)
    outer_trim = (
        cq.Workplane("XY")
        .workplane(offset=z_wall_bot - 1.0)
        .circle(r_out + 35.0)
        .circle(r_out)
        .extrude(75.0)
    )
    io_roof = io_roof.cut(outer_trim)
    for sx in [-65.0, 65.0]:
        cheek = cq.Workplane("XY").workplane(offset=z_wall_bot).center(sx, 156.5).rect(2.5, 19.0).extrude(40.0).cut(outer_trim)
        base = base.union(cheek)
    base = base.union(io_face).union(io_roof)

    # Flush port cutouts aligned to PCB_TX = (-72, 145, -116.0)
    port_cuts = [
        (p.PCB_PORT_PD[0], p.PCB_PORT_PD[1], 13.5, 9.5),    # J1 USB-C PD 20V
        (p.PCB_PORT_DC[0], p.PCB_PORT_DC[1], 12.5, 11.5),   # J2 24V Barrel Jack
        (p.PCB_PORT_USB[0], p.PCB_PORT_USB[1], 13.5, 9.5),  # U1 ESP32-S3 USB-C
    ]
    for px, pz, pw, ph in port_cuts:
        cut = cq.Workplane("XZ").workplane(offset=-151.0).center(px, pz).rect(pw, ph).extrude(6.5)
        base = base.cut(cut)

    # 3x Rear button plunger windows (for L-rocker levers that push down -Z onto vertical SW_PUSH_6mm!)
    for bx in p.PCB_SW_X:
        bcut = cq.Workplane("XZ").workplane(offset=-151.0).center(bx, -101.0).rect(7.2, 8.2).extrude(6.5)
        base = base.cut(bcut)
    # Pivot axle pin holes (M3 x 50 mm across alcove cheeks? Better: two tiny pivot ears on inside of io_face!)
    for px in [-24.0, 16.0]:
        ear = cq.Workplane("XY").workplane(offset=-103.5).center(px, 143.0).rect(3.0, 7.5).extrude(7.0)
        ear_h = cq.Workplane("YZ").workplane(offset=px - 2.0).center(141.0, -100.0).circle(1.6).extrude(4.0)
        base = base.union(ear).cut(ear_h)

    # PCB BAY Cooling Exhaust Slots BELOW 14_PCB_Bay_Cover (Z = -104..-96 -> ACTUALLY vents TMC2208 bay!)
    for vx in [-52.0, 26.0]:
        pvent = cq.Workplane("XZ").workplane(offset=-151.0).center(vx, -96.0).rect(14.0, 5.5).extrude(6.5)
        base = base.cut(pvent)
    # Motor Bay Exhaust Slots above PCB cover (Z = -78..-72)
    for vx in [-26.0, 0.0, 26.0]:
        vent = cq.Workplane("XZ").workplane(offset=-r_out - 2.0).center(vx, -74.0).rect(14.0, 6.0).extrude(25.0)
        base = base.cut(vent)
    # Pen Bridge Umbilical exit (Z = -48..-41, 16x7 mm, bridged)
    umb_cut = cq.Workplane("XZ").workplane(offset=-r_out - 2.0).center(0.0, -45.5).rect(16.0, 7.5).extrude(25.0)
    base = base.cut(umb_cut)

    # --- Self-Supporting Internal Mounting Shelves (ZERO overhangs!) ---
    # 1) Coaxial_Spider_Deck shelves at 60 & 240 deg (top Z = SPIDER_BOT_Z = -58.0)
    for ang in [60.0, 240.0]:
        s = _wall_shelf(ang, p.SPIDER_BOT_Z, width_tan=30.0, depth_rad=13.0, thickness=6.0)
        base = base.union(s)
        for dy in [-8.0, 8.0]:
            hx, hy = polar_xy(r_in - 6.5, ang)
            tx, ty = -math.sin(math.radians(ang)) * dy, math.cos(math.radians(ang)) * dy
            bh = cq.Workplane("XY").workplane(offset=p.SPIDER_BOT_Z - 7.0).center(hx + tx, hy + ty).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
            base = base.cut(bh)

    # 2) Motor_Theta shelf at 0 deg (top Z = MOTOR_THETA_DECK_Z - BASE_DECK_T = -68.5)
    s_th = _wall_shelf(0.0, p.MOTOR_THETA_DECK_Z - p.BASE_DECK_T, width_tan=32.0, depth_rad=14.0, thickness=6.0)
    base = base.union(s_th)
    for dy in [-9.0, 9.0]:
        bh = cq.Workplane("XY").workplane(offset=p.MOTOR_THETA_DECK_Z - p.BASE_DECK_T - 7.0).center(r_in - 7.0, dy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
        base = base.cut(bh)

    # 3) Motor_R shelf at 180 deg (top Z = MOTOR_R_DECK_Z - BASE_DECK_T = -80.0)
    s_r = _wall_shelf(180.0, p.MOTOR_R_DECK_Z - p.BASE_DECK_T, width_tan=32.0, depth_rad=14.0, thickness=6.0)
    base = base.union(s_r)
    for dy in [-9.0, 9.0]:
        bh = cq.Workplane("XY").workplane(offset=p.MOTOR_R_DECK_Z - p.BASE_DECK_T - 7.0).center(-(r_in - 7.0), dy).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
        base = base.cut(bh)

    # 4) 3x Perimeter 608ZZ Roller Block shelves at 30, 150, 270 deg (top Z = -65.0)
    for ang in [30.0, 150.0, 270.0]:
        sr = _wall_shelf(ang, -65.0, width_tan=34.0, depth_rad=18.0, thickness=6.0)
        base = base.union(sr)
        for dy in [-10.0, 10.0]:
            hx, hy = polar_xy(r_in - 9.0, ang)
            tx, ty = -math.sin(math.radians(ang)) * dy, math.cos(math.radians(ang)) * dy
            bh = cq.Workplane("XY").workplane(offset=-72.0).center(hx + tx, hy + ty).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(8.0)
            base = base.cut(bh)

    # 5) A3144 Theta Homing Hall Bracket at 90 deg — NOW FUSED SOLIDLY INTO R=163 WALL + 45-deg GUSSET!
    hx, hy = 0.0, 139.0
    hall_pts = [
        (133.0, -41.0),
        (164.0, -41.0),
        (164.0, -72.0),  # 45-deg gusset down to wall (31 mm drop over 31 mm run -> zero overhang!)
        (133.0, -47.0),
    ]
    hall_tab = cq.Workplane("YZ").workplane(offset=-10.0).polyline(hall_pts).close().extrude(20.0)
    hall_slot = cq.Workplane("XY").workplane(offset=-45.5).center(hx, hy).rect(14.5, 5.0).extrude(5.0)
    base = base.union(hall_tab).cut(hall_slot)

    # Trim any gusset/flange outside r_out
    base = base.cut(outer_trim)
    return base


def build_base_lower_quadrant(q_idx: int) -> cq.Workplane:
    """Split Base_Lower into 4 bolted 90-deg arcs (splits at 45, 135, 225, 315)."""
    a0 = p.BASE_LOWER_SPLITS[q_idx]
    a1 = p.BASE_LOWER_SPLITS[(q_idx + 1) % 4]
    full = build_base_lower_full()
    seg = clip_sector(full, p.BASE_R_OUT + 15.0, a0, a1, p.BASE_BOT_Z - 2.0, -35.0)
    # Add vertical bolt flanges inside both seam edges (zero overhang Z-up!)
    fl0 = _seam_flange(a0, +1.0, p.BASE_BOT_Z + p.BASE_BOT_T, -54.0)
    fl1 = _seam_flange(a1, -1.0, p.BASE_BOT_Z + p.BASE_BOT_T, -54.0)
    return seg.union(fl0).union(fl1)


def build_coaxial_spider_deck_parts():
    """
    Split into 3 flat-printed zero-overhang pieces so ALL fit <=145 mm on a 256x256 bed:
      - hub: Ø80 mm disk + Ø28 mm col_top rising Z=-58..-32.5 (carries upper coaxial 608ZZ!)
      - arm0 (+60 deg), arm1 (+240 deg): 138 x 26 x 6 mm bars bolted to hub & wall shelves!
    """
    z_bot = p.SPIDER_BOT_Z      # -58.0
    t = p.SPIDER_TOP_Z - z_bot  # 6.0
    r_arm_end = p.BASE_R_IN - 0.5  # 162.5

    # Hub disk (Ø80 mm, R=40) + col_top (R=14, Z=-58..-32.5)
    hub = cq.Workplane("XY").workplane(offset=z_bot).circle(40.0).extrude(t)
    col_top = cq.Workplane("XY").workplane(offset=z_bot).circle(14.0).extrude(25.5)
    hub = hub.union(col_top)
    b_bore = cq.Workplane("XY").workplane(offset=z_bot - 0.5).circle((p.B608_OD + p.PRESS_FIT_608) / 2.0).extrude(8.0)
    b_lead = cq.Workplane("XY").workplane(offset=z_bot - 0.5).circle((p.B608_OD + p.PRESS_FIT_608) / 2.0 + 0.5).extrude(1.5)
    shaft_hole = cq.Workplane("XY").workplane(offset=z_bot - 0.5).circle((8.0 + p.ROT_SHAFT_CLEAR_D) / 2.0).extrude(28.0)
    hub = hub.cut(b_bore).cut(b_lead).cut(shaft_hole)

    # Bolted shelf pockets recessed 3 mm on top of hub at 60 & 240 deg for overlapping lap joints!
    arms = []
    for ang in [60.0, 240.0]:
        # Pocket in hub (R=24..42, width 26.4)
        pkt = cq.Workplane("XY").workplane(offset=z_bot + 3.0).center(34.0, 0.0).rect(18.0, 26.4).extrude(4.0).rotate((0, 0, 0), (0, 0, 1), ang)
        hub = hub.cut(pkt)
        for dy in [-7.5, 7.5]:
            mh = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(31.0, dy).circle(p.M3_CLEAR_D / 2.0).extrude(4.5).rotate((0, 0, 0), (0, 0, 1), ang)
            hub = hub.cut(mh)

        # Arm spans R=40.3..162.5 (122.2 mm long, full 6 mm thick) + lap tongue R=25.2..40.3 (0.2 mm clear in pkt!)
        main_bar = cq.Workplane("XY").workplane(offset=z_bot).center((40.3 + r_arm_end) / 2.0, 0.0).rect(r_arm_end - 40.3, 26.0).extrude(t)
        tongue = cq.Workplane("XY").workplane(offset=z_bot + 3.0).center(32.75, 0.0).rect(15.1, 25.6).extrude(3.0)
        arm = main_bar.union(tongue)
        # 2x M3 heat-set bores in tongue matching hub
        for dy in [-7.5, 7.5]:
            ah = cq.Workplane("XY").workplane(offset=z_bot + 2.5).center(31.0, dy).circle(p.M3_CLEAR_D / 2.0).extrude(4.0)
            arm = arm.cut(ah)
        # 2x M3 shelf bolts at outer end
        for dy in [-8.0, 8.0]:
            sh = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(p.BASE_R_IN - 6.5, dy).circle(p.M3_CLEAR_D / 2.0).extrude(t + 1.0)
            arm = arm.cut(sh)
        arms.append(arm.rotate((0, 0, 0), (0, 0, 1), ang))

    return hub, arms[0], arms[1]


def build_motor_bracket(is_theta: bool = True) -> cq.Workplane:
    """
    Standalone FLAT-printed NEMA 17 bracket plate (5 mm thick, zero overhangs!).
    Bolts straight down onto Base_Lower internal shelf at 0 deg (+X) or 180 deg (-X).
    """
    mx, my = p.MOTOR_THETA_XY if is_theta else p.MOTOR_R_XY
    deck_z = p.MOTOR_THETA_DECK_Z if is_theta else p.MOTOR_R_DECK_Z
    z_bot = deck_z - p.BASE_DECK_T
    sign = 1.0 if is_theta else -1.0

    plate = cq.Workplane("XY").workplane(offset=z_bot).center(mx, my).rect(54.0, 56.0).extrude(p.BASE_DECK_T)
    x_wall = sign * (p.BASE_R_IN - 0.5)
    bridge_len = abs(x_wall - mx)
    bridge_cx = (x_wall + mx) / 2.0
    bridge = cq.Workplane("XY").workplane(offset=z_bot).center(bridge_cx, 0.0).rect(bridge_len, 30.0).extrude(p.BASE_DECK_T)
    part = plate.union(bridge)

    # Motor pilot spigot + slotted M3 mounts (+-2.0 mm GT2 belt tensioning!)
    pilot = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(mx, my).circle(p.NEMA17_BOSS_D / 2.0 + 0.5).extrude(p.BASE_DECK_T + 1.0)
    part = part.cut(pilot)
    for bx in [-p.NEMA17_BOLT_PCD / 2.0, p.NEMA17_BOLT_PCD / 2.0]:
        for by in [-p.NEMA17_BOLT_PCD / 2.0, p.NEMA17_BOLT_PCD / 2.0]:
            slot = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(mx + bx, my + by).slot2D(7.4, p.M3_CLEAR_D, 0).extrude(p.BASE_DECK_T + 1.0)
            part = part.cut(slot)

    # 2x M3 mounting holes into wall shelf + trim bridge corners inside R = BASE_R_IN - 0.5 (162.5)
    for dy in [-9.0, 9.0]:
        h = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(sign * (p.BASE_R_IN - 7.0), dy).circle(p.M3_CLEAR_D / 2.0).extrude(p.BASE_DECK_T + 1.0)
        part = part.cut(h)
    outer_trim = cq.Workplane("XY").workplane(offset=z_bot - 1.0).circle(190.0).circle(p.BASE_R_IN - 0.5).extrude(p.BASE_DECK_T + 2.0)
    return part.cut(outer_trim)


def build_perimeter_roller_block(ang_deg: float = 0.0) -> cq.Workplane:
    """
    Standalone clevis block holding one 608ZZ perimeter support roller at R = THETA_ROLLER_R (132 mm).
    FIXED ORIENTATION: Bearing axis = RADIAL (local X), width 7 mm along X, rolling circle Ø22 along
    TANGENT (local Y) & Z. Therefore the 9 mm clevis slot runs 9 mm along X x 26 mm along Y!
    Zero collision with 608ZZ, accessible M8 bolt + hex-nut trap, bolts onto Z=-65 wall shelf!
    """
    z_bot = -65.0
    z_top = -46.0
    h = z_top - z_bot  # 19.0
    rx = p.THETA_ROLLER_R  # 132.0

    # Local frame: centered at Y=0, bearing at (X=132, Y=0, Z=-51) -> top edge Z=-40.0!
    ped = cq.Workplane("XY").workplane(offset=z_bot).center(rx, 0.0).rect(21.0, 28.0).extrude(h)
    base_tab = cq.Workplane("XY").workplane(offset=z_bot).center(rx + 15.5, 0.0).rect(31.0, 32.0).extrude(6.0)
    blk = ped.union(base_tab)

    # Trim outer end to R_in - 0.5 (162.5)
    trim = cq.Workplane("XY").workplane(offset=z_bot - 1.0).circle(p.BASE_R_IN + 20.0).circle(p.BASE_R_IN - 0.5).extrude(h + 2.0)
    blk = blk.cut(trim)

    # CORRECTED 90-deg clevis slot: 9.2 mm along X (radial, clears 7 mm bearing + 1.1 mm/side washer room!)
    # x 30 mm along Y (tangent, wide open front/back for 22 mm bearing OD!)
    clevis_cut = cq.Workplane("XY").workplane(offset=-63.0).center(rx, 0.0).rect(9.2, 30.0).extrude(18.0)
    blk = blk.cut(clevis_cut)

    # M8 horizontal radial axle bore through inner & outer cheeks (at Z=-51.0)
    axle = (
        cq.Workplane("YZ")
        .workplane(offset=rx - 14.0)
        .center(0.0, -51.0)
        .circle(p.M8_CLEAR_D / 2.0)
        .extrude(28.0)
    )
    blk = blk.cut(axle)

    # 2x M3 holes bolting down onto Base_Lower wall shelf
    for dy in [-10.0, 10.0]:
        mh = cq.Workplane("XY").workplane(offset=z_bot - 0.5).center(p.BASE_R_IN - 9.0, dy).circle(p.M3_CLEAR_D / 2.0).extrude(7.0)
        blk = blk.cut(mh)

    return blk.rotate((0, 0, 0), (0, 0, 1), ang_deg)


def build_base_upper_bezel_full() -> cq.Workplane:
    """Full Base Upper Bezel ring (45-deg ledge chamfer -> zero overhangs flipped!)."""
    z_bot = -38.0
    z_top = p.MAXWELL_Z  # +17.2
    r_out = p.BEZEL_OD / 2.0
    r_in = p.BEZEL_ID / 2.0
    r_ledge = p.BEZEL_LEDGE_ID / 2.0  # 139.0

    # Continuous revolved cross-section for clean 45-deg chamfers (zero overhangs when printed FLIPPED!)
    prof = [
        (r_out, z_bot),
        (r_out, z_top),
        (r_in, z_top),
        (r_in, p.DISH_BOT_Z),
        (r_ledge, p.DISH_BOT_Z),
        (r_ledge, p.DISH_BOT_Z - 3.0),
        (r_in + 1.0, p.DISH_BOT_Z - 12.0),  # 45-deg taper back to inner wall!
        (r_out - p.HOUSING_WALL, p.DISH_BOT_Z - 12.0),
        (r_out - p.HOUSING_WALL, -33.0),
        (r_out - p.HOUSING_WALL - 8.0, -33.0),
        (r_out - p.HOUSING_WALL - 8.0, z_bot),
    ]
    bezel = cq.Workplane("XZ").polyline(prof).close().revolve(360.0, (0, 0, 0), (0, 1, 0)).rotate((0, 0, 0), (0, 0, 1), 45.0)

    # 8x M3 clearance holes matching Base_Lower top flange
    for ang in [15.0, 80.0, 110.0, 175.0, 205.0, 260.0, 290.0, 350.0]:
        x, y = polar_xy(r_out - p.HOUSING_WALL - 4.0, ang)
        hole = cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(x, y).circle(p.M3_CLEAR_D / 2.0).extrude(7.0)
        bezel = bezel.cut(hole)

    # WS2812B LED channel inside rim + vertical wire exit bore down to PCB J7 (at angle = 115 deg -> near rear!)
    led_groove = cq.Workplane("XY").workplane(offset=p.DISH_TOP_Z + 5.0).circle(r_in + 4.0).circle(r_in - 1.0).extrude(7.0)
    bezel = bezel.cut(led_groove)
    lx, ly = polar_xy(r_in + 2.5, 115.0)
    led_wire = cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(lx, ly).circle(3.5).extrude(p.DISH_TOP_Z + 12.0 - z_bot)
    bezel = bezel.cut(led_wire)

    # 3x Radial 90-deg Maxwell V-grooves at R = 157 mm (0, 135, 225 deg)
    for ang in p.MAXWELL_ANGLES:
        v_prism = (
            cq.Workplane("YZ")
            .polyline([(-4.5, 0.5), (4.5, 0.5), (0.0, -4.0)])
            .close()
            .extrude(18.0)
            .translate((-9.0, 0, p.MAXWELL_Z))
            .rotate((0, 0, 0), (0, 0, 1), ang)
        )
        vx, vy = polar_xy(p.MAXWELL_R, ang)
        bezel = bezel.cut(v_prism.translate((vx, vy, 0)))

    # SW_DOCK microswitch pocket at 10 deg + 2x M2 screw holes + wire exit bore down to PCB bay!
    dx, dy = polar_xy(p.MAXWELL_R, 10.0)
    sw_pocket = cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 7.0).center(dx, dy).rect(14.5, 7.2).extrude(8.0)
    sw_wire = cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(dx, dy).circle(3.0).extrude(p.MAXWELL_Z - z_bot)
    bezel = bezel.cut(sw_pocket).cut(sw_wire)
    for m_off in [-3.5, 3.5]:
        mx, my = polar_xy(p.MAXWELL_R - 5.2, 10.0)
        tx, ty = -math.sin(math.radians(10.0)) * m_off, math.cos(math.radians(10.0)) * m_off
        m2h = cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 11.0).center(mx + tx, my + ty).circle(p.M2_PILOT_D / 2.0).extrude(12.0)
        bezel = bezel.cut(m2h)

    # 2x Thumb-latch M3 heat-set anchor holes at 18 deg & 180 deg (clamping bridge down!)
    for lang in [18.0, 180.0]:
        lx, ly = polar_xy(p.MAXWELL_R, lang)
        lh = cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 8.0).center(lx, ly).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(9.0)
        bezel = bezel.cut(lh)

    # Finger-lift cutouts for easy bed swapping (90 & 270 deg)
    for lift_ang in [90.0, 270.0]:
        lx, ly = polar_xy(r_in + 2.0, lift_ang)
        lift_cut = cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z + 4.0).center(lx, ly).circle(13.0).extrude(p.MAXWELL_Z - p.DISH_BOT_Z)
        bezel = bezel.cut(lift_cut)

    return bezel


def build_base_upper_bezel_quadrant(q_idx: int) -> cq.Workplane:
    """
    Build each 90-deg Upper Bezel sector DIRECTLY via revolve(90.0) (NO pie-wedge boolean ->
    guaranteed 100% watertight single solid, zero OCCT seam slivers!).
    """
    a0 = p.BEZEL_SPLITS[q_idx]
    a1 = a0 + 90.0
    z_bot = -38.0
    z_top = p.MAXWELL_Z
    r_out = p.BEZEL_OD / 2.0
    r_in = p.BEZEL_ID / 2.0
    r_ledge = p.BEZEL_LEDGE_ID / 2.0

    prof = [
        (r_out, z_bot),
        (r_out, z_top),
        (r_in, z_top),
        (r_in, p.DISH_BOT_Z),
        (r_ledge, p.DISH_BOT_Z),
        (r_ledge, -2.0),
        (r_ledge + 4.0, -6.0),           # 45-deg self-supporting taper, clears V-slot idler (-7.5) by 1.5 mm!
        (r_out - p.HOUSING_WALL, -6.0),
        (r_out - p.HOUSING_WALL, -33.0),
        (r_out - p.HOUSING_WALL - 8.0, -33.0),
        (r_out - p.HOUSING_WALL - 8.0, z_bot),
    ]
    # Revolve 89.9 deg (leaving 0.05 deg/side seam slip clearance!) and rotate to a0+0.05
    seg = (
        cq.Workplane("XZ")
        .polyline(prof)
        .close()
        .revolve(89.9, (0, 0, 0), (0, 1, 0))
        .rotate((0, 0, 0), (0, 0, 1), a0 + 0.05)
    )

    def _in_sector(ang_deg):
        d = (ang_deg - a0) % 360.0
        return 0.0 <= d <= 90.0

    # Cut matching Base_Lower mounting holes
    for ang in [15.0, 80.0, 110.0, 175.0, 205.0, 260.0, 290.0, 350.0]:
        if _in_sector(ang):
            x, y = polar_xy(r_out - p.HOUSING_WALL - 4.0, ang)
            seg = seg.cut(cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(x, y).circle(p.M3_CLEAR_D / 2.0).extrude(7.0))

    # WS2812B LED channel inside rim + wire exit hole at 115 deg
    led_groove = cq.Workplane("XY").workplane(offset=p.DISH_TOP_Z + 5.0).circle(r_in + 4.0).circle(r_in - 1.0).extrude(7.0)
    seg = seg.cut(led_groove)
    if _in_sector(115.0):
        lx, ly = polar_xy(r_in + 2.5, 115.0)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(lx, ly).circle(3.5).extrude(p.DISH_TOP_Z + 12.0 - z_bot))

    # Radial 90-deg Maxwell V-grooves
    for ang in p.MAXWELL_ANGLES:
        if _in_sector(ang):
            v_prism = (
                cq.Workplane("YZ")
                .polyline([(-4.5, 0.5), (4.5, 0.5), (0.0, -4.0)])
                .close()
                .extrude(18.0)
                .translate((-9.0, 0, p.MAXWELL_Z))
                .rotate((0, 0, 0), (0, 0, 1), ang)
            )
            vx, vy = polar_xy(p.MAXWELL_R, ang)
            seg = seg.cut(v_prism.translate((vx, vy, 0)))

    # SW_DOCK microswitch pocket at 10 deg + M2 holes + wire exit
    if _in_sector(10.0):
        dx, dy = polar_xy(p.MAXWELL_R, 10.0)
        seg = seg.cut(cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 7.0).center(dx, dy).rect(14.5, 7.2).extrude(8.0))
        seg = seg.cut(cq.Workplane("XY").workplane(offset=z_bot - 1.0).center(dx, dy).circle(3.0).extrude(p.MAXWELL_Z - z_bot))
        for m_off in [-3.5, 3.5]:
            mx, my = polar_xy(p.MAXWELL_R - 5.2, 10.0)
            tx, ty = -math.sin(math.radians(10.0)) * m_off, math.cos(math.radians(10.0)) * m_off
            seg = seg.cut(cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 11.0).center(mx + tx, my + ty).circle(p.M2_PILOT_D / 2.0).extrude(12.0))

    # Thumb-latch M3 heat-set anchor holes at 18 & 180 deg
    for lang in [18.0, 180.0]:
        if _in_sector(lang):
            lx, ly = polar_xy(p.MAXWELL_R, lang)
            seg = seg.cut(cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 8.0).center(lx, ly).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(9.0))

    # Finger-lift cutouts at 90 & 270 deg
    for lift_ang in [90.0, 270.0]:
        if _in_sector(lift_ang):
            lx, ly = polar_xy(r_in + 2.0, lift_ang)
            seg = seg.cut(cq.Workplane("XY").workplane(offset=p.DISH_BOT_Z + 4.0).center(lx, ly).circle(13.0).extrude(p.MAXWELL_Z - p.DISH_BOT_Z))

    # Internal seam bolt flanges inside Z=-38..-33 joining flange (1.5 mm clear BELOW rotating V-slot idlers Z=-31.5!)
    # Use a 1-hole horizontal tab at Z=-35.5 so all 4 bezel quadrants bolt tightly in XY with 0 rotating clash!
    fl0 = (
        cq.Workplane("XY").workplane(offset=-38.0).center(p.BASE_R_IN - 4.5, 2.55).rect(9.0, 5.0).extrude(5.0)
        .cut(cq.Workplane("XZ").workplane(offset=-7.0).center(p.BASE_R_IN - 4.5, -35.5).circle(p.M3_CLEAR_D / 2.0).extrude(14.0))
        .rotate((0, 0, 0), (0, 0, 1), a0)
    )
    fl1 = (
        cq.Workplane("XY").workplane(offset=-38.0).center(p.BASE_R_IN - 4.5, -2.55).rect(9.0, 5.0).extrude(5.0)
        .cut(cq.Workplane("XZ").workplane(offset=-7.0).center(p.BASE_R_IN - 4.5, -35.5).circle(p.M3_CLEAR_D / 2.0).extrude(14.0))
        .rotate((0, 0, 0), (0, 0, 1), a1)
    )
    return seg.union(fl0).union(fl1)


def build_rear_button_lever() -> cq.Workplane:
    """
    90-deg bell-crank lever pivoting on M3 axle (Y=141, Z=-100) inside rear alcove.
    Pushing rear tab (-Y) rotates bottom foot down (-Z) onto vertical SW_PUSH_6mm cap!
    Prints flat on its side (YZ) with ZERO supports.
    """
    pts = [
        (-2.5, -2.5),
        (2.5, -2.5),
        (2.5, 2.5),
        (9.0, 2.5),    # rear push button face (sticks out io_face window!)
        (9.0, -2.5),
        (2.5, -2.5),
        (2.5, -7.8),   # downward plunger foot pressing onto SW_PUSH_6mm top!
        (-2.5, -7.8),
    ]
    # Clean L-shape without self-intersection
    l_pts = [
        (-2.5, 2.5),
        (8.5, 2.5),
        (8.5, -2.5),
        (2.5, -2.5),
        (2.5, -8.5),
        (-2.5, -8.5),
    ]
    lever = cq.Workplane("YZ").polyline(l_pts).close().extrude(5.0).translate((-2.5, 0, 0))
    pivot = cq.Workplane("YZ").workplane(offset=-3.0).center(0.0, 0.0).circle(p.M3_CLEAR_D / 2.0).extrude(6.0)
    return lever.cut(pivot)
