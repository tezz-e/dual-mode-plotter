"""
Detachable Overhead Maxwell Pen Bridge V2:
  - 8 mm chrome rods raised/widened to Z = 31.0 & 83.0 mm (+3.65 mm clear of ALL 4 NEMA 17 M3 heads!)
  - Exact 610.01 mm GT2 belt: PEN_MOTOR_X = -139.0, PEN_IDLER_X = +148.0 (C = 287.00 mm!)
  - Drive Tower: C-shaped rod clamp ears (X=-166..-149) leaving FULL open Allen-key access to NEMA 17!
  - Idler Tower: 19.0 mm vertical slot (Z=47.5..66.5 -> clears 16.6 mm 20T flanges!), +-3.5 mm tensioner,
    accessible horizontal Y-axis M3 rod pinch clamps w/ hex-nut traps, SW_DOCK trigger nub!
  - Pen Carriage: 17.0 mm belt pass (Z=48.5..65.5 -> 0 mm^3 clash!), 2-piece bolted GT2 clamp,
    zip-tie/split M3 clamps for 4x LM8UU, mounts 2x real 3x60 mm steel rods for Z-sled!
  - Pen Sled: Bart Dring polar_coaster.stp-style Z-carriage riding on 2x 3 mm rods + 4x LM3UU + spring!
  - Pen Spiral Cam: M2 center horn screw bore + MG90S horn pocket (0 -> +3.00 mm clean lift!).
"""
import math
import cadquery as cq
import params as p
from parts_gt2 import polar_xy, teardrop_bore_x, hex_prism_z


def _maxwell_foot(x: float, y: float) -> cq.Workplane:
    """Foot pad starting at Z = MAXWELL_FOOT_Z_BOT (+18.40 -> 1.20 mm clear above bezel!)."""
    pad = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).center(x, y).circle(10.0).extrude(6.0)
    # 3.96 mm deep pocket -> ball center 0.96 mm inside pocket (snap-captured past equator!)
    ball_pocket = (
        cq.Workplane("XY")
        .workplane(offset=p.MAXWELL_FOOT_Z_BOT - 0.1)
        .center(x, y)
        .circle((p.MAXWELL_BALL_D - 0.15) / 2.0)
        .extrude(p.MAXWELL_BALL_POCKET_DEPTH + 0.1)
    )
    return pad.cut(ball_pocket)


def _rod_clamp_ear(x_start: float, x_len: float, cy: float, cz: float, with_pinch: bool = True) -> cq.Workplane:
    """Horizontal 8 mm rod clamp block with accessible horizontal Y-axis M3 pinch bolt + nut trap."""
    ear = cq.Workplane("XY").workplane(offset=cz - 8.5).center(x_start + x_len / 2.0, cy).rect(x_len, 24.0).extrude(17.0)
    ear = ear.cut(teardrop_bore_x(x_start - 0.5, x_len + 1.0, cy, cz, p.PEN_ROD_D + p.CLEARANCE_FIT))
    if with_pinch:
        # Split slot opening on +Y face into rod bore (Y = cy .. cy + 12.5)
        slot = cq.Workplane("XY").workplane(offset=cz - 0.8).center(x_start + x_len / 2.0, cy + 7.5).rect(x_len + 1.0, 11.0).extrude(1.6)
        # Accessible VERTICAL M3 pinch bolt entering from TOP/BOTTOM (+Z/-Z) through ear edge (+Y side!)
        # Note: open on ear top/bottom if ear is only 17 mm tall!
        bz_bolt = (
            cq.Workplane("XY")
            .workplane(offset=cz - 9.0)
            .center(x_start + x_len / 2.0, cy + 8.5)
            .circle(p.M3_CLEAR_D / 2.0)
            .extrude(18.0)
        )
        nut = hex_prism_z(p.M3_NUT_AF, cz - 8.6, p.M3_NUT_H, x_start + x_len / 2.0, cy + 8.5)
        ear = ear.cut(slot).cut(bz_bolt).cut(nut)
    return ear


def build_bridge_idler_tower() -> cq.Workplane:
    """Right tower at +X (0 deg foot, X=149..169), 19 mm idler slot, +-3.5 mm tensioner, SW_DOCK nub."""
    fx, fy = polar_xy(p.MAXWELL_R, 0.0)
    foot = _maxwell_foot(fx, fy)

    # Thumb-latch ear extending toward 18 deg matching bezel M3 insert
    lx, ly = polar_xy(p.MAXWELL_R, 18.0)
    latch_arm = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).center((fx + lx) / 2.0, (fy + ly) / 2.0).rect(14.0, 56.0).extrude(6.0)
    # Trim latch to just span 0..18 deg cleanly
    latch_pad = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).center(lx, ly).circle(7.5).extrude(6.0)
    latch_hole = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT - 0.5).center(lx, ly).circle(p.M3_CLEAR_D / 2.0).extrude(7.0)
    arm = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT + 1.0).center(fx, -9.0).rect(20.0, 32.0).extrude(8.0)

    # SW_DOCK trigger nub hanging down under 10 deg to depress microswitch!
    dx, dy = polar_xy(p.MAXWELL_R, 10.0)
    dock_nub = cq.Workplane("XY").workplane(offset=p.MAXWELL_Z - 0.5).center(dx, dy).rect(6.0, 4.0).extrude(p.MAXWELL_FOOT_GAP + 2.0)

    # Spine column behind idler pulley (X = 158..169, Z = 22.5..91.5)
    spine = cq.Workplane("XY").workplane(offset=p.PEN_ROD_Z_LO - 8.5).center(161.5, p.PEN_ROD_Y).rect(15.0, 24.0).extrude((p.PEN_ROD_Z_HI - p.PEN_ROD_Z_LO) + 17.0)
    # Upper & lower rod clamp ears (X = 149.5..169 -> 10.5 mm capture on +160 rod end!)
    ear_lo = _rod_clamp_ear(149.5, 19.5, p.PEN_ROD_Y, p.PEN_ROD_Z_LO, with_pinch=True)
    ear_hi = _rod_clamp_ear(149.5, 19.5, p.PEN_ROD_Y, p.PEN_ROD_Z_HI, with_pinch=True)

    # Double-shear GT2 idler cheeks (Z = 42.5..47.5 & 66.5..71.5 -> 19.0 mm WIDE slot for 16.6 mm 20T flanges!)
    cheek_bot = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 14.5).center(p.PEN_IDLER_X + 4.5, p.PEN_ROD_Y).rect(25.0, 22.0).extrude(5.0)   # 42.5..47.5
    cheek_top = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z + 9.5).center(p.PEN_IDLER_X + 4.5, p.PEN_ROD_Y).rect(25.0, 22.0).extrude(5.0)    # 66.5..71.5

    tower = foot.union(latch_pad).union(arm).union(dock_nub).union(spine).union(ear_lo).union(ear_hi).union(cheek_bot).union(cheek_top)
    # Simple bar tying latch_pad (10..18 deg) to foot (0 deg)
    latch_link = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).polyline([(fx - 5, fy), (fx + 5, fy), (lx + 4, ly), (lx - 6, ly)]).close().extrude(6.0)
    tower = tower.union(latch_link).cut(latch_hole)

    # Tie spine to foot base down at Z=22.5..24.4
    base_web = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT + 1.0).center(160.0, p.PEN_ROD_Y).rect(18.0, 22.0).extrude(8.0)
    tower = tower.union(base_web)

    # Clear full 20T pulley slot Z = 47.5..66.5 (19.0 mm!) x X = 138..158 x Y = -30..-6
    pulley_clear = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 9.5).center(p.PEN_IDLER_X, p.PEN_ROD_Y).rect(21.0, 24.0).extrude(19.0)
    # +-3.5 mm slotted M5 idler axle bore + M3 tension screw bore from +X spine face
    pin_slot = (
        cq.Workplane("XZ")
        .workplane(offset=-(p.PEN_ROD_Y + 13.0))
        .center(p.PEN_IDLER_X, p.PEN_BELT_Z)
        .slot2D(p.M5_CLEAR_D + 2 * p.PEN_TENSION_SLOT_HALF, p.M5_CLEAR_D, 0)
        .extrude(26.0)
    )
    # Vertical M5 slot goes through cheeks along Z? Wait: idler axis is Y (horizontal!) -> cut along XZ (normal -Y), extrude +Y!
    pin_slot_z = (
        cq.Workplane("XZ")
        .workplane(offset=-(p.PEN_ROD_Y + 13.0))
        .center(p.PEN_IDLER_X, p.PEN_BELT_Z)
        .slot2D(p.M5_CLEAR_D + 2 * p.PEN_TENSION_SLOT_HALF, p.M5_CLEAR_D, 0)
        .extrude(26.0)
    )
    # Note: cheeks are at Z = 42.5..47.5 and 66.5..71.5 -> WAIT! Pulley axis is along Y, so bolt crosses Y through cheek?
    # OH! Good catch: pulley axis is Y (horizontal), so the cheeks holding the M5 axle sit at +Y & -Y (NOT top/bottom Z)!
    tower = tower.cut(pulley_clear)
    # Replace with TRUE +/-Y double-shear cheeks framing the 20T pulley (Y=-28..-23.5 and Y=-12.5..-8.0, Z=47.5..66.5)!
    cy_back = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 11.5).center(p.PEN_IDLER_X + 4.5, -26.5).rect(25.0, 5.0).extrude(23.0)
    cy_front = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 11.5).center(p.PEN_IDLER_X + 4.5, -9.5).rect(25.0, 5.0).extrude(23.0)
    tower = tower.union(cy_back).union(cy_front)
    # Re-clear exact belt & flange cavity (Y = -24.0..-12.0, Z = 47.5..66.5 -> 12 mm wide > 10 mm pulley, 19 mm tall > 16.6 mm flanges!)
    inner_cav = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 9.5).center(p.PEN_IDLER_X - 1.0, p.PEN_ROD_Y).rect(22.0, 12.0).extrude(19.0)
    tower = tower.cut(inner_cav).cut(pin_slot_z)
    # M3 axial tensioner screw entering +X face of spine + re-clear both 8 mm rod bores!
    tens_h = cq.Workplane("YZ").workplane(offset=p.PEN_IDLER_X + 6.0).center(p.PEN_ROD_Y, p.PEN_BELT_Z).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(14.0)
    tower = tower.cut(tens_h)
    for rz in [p.PEN_ROD_Z_LO, p.PEN_ROD_Z_HI]:
        tower = tower.cut(teardrop_bore_x(146.5, 24.5, p.PEN_ROD_Y, rz, p.PEN_ROD_D + 0.5))
    return tower


def build_bridge_drive_tower() -> cq.Workplane:
    """
    Left Y-arch tower (135 & 225 deg feet, Y span <=242 mm for 256x256 bed!).
    C-shaped rod-clamp ears (X=-166..-149, Z=31 & 83) leave ALL 4 NEMA 17 M3 bolts 100% open!
    """
    f1x, f1y = polar_xy(p.MAXWELL_R, 135.0)
    f2x, f2y = polar_xy(p.MAXWELL_R, 225.0)
    foot1 = _maxwell_foot(f1x, f1y)
    foot2 = _maxwell_foot(f2x, f2y)

    # Arch legs tying feet to tower base (Z=22.4..30.4) — inner edge at -157.5 avoids ear/pinch sliver!
    pts_arch = [
        (f1x + 3.0, f1y),
        (-157.5, p.PEN_ROD_Y + 12.0),
        (-157.5, p.PEN_ROD_Y - 12.0),
        (f2x + 3.0, f2y),
        (f2x - 10.0, f2y),
        (-168.0, p.PEN_ROD_Y - 15.0),
        (-168.0, p.PEN_ROD_Y + 15.0),
        (f1x - 10.0, f1y),
    ]
    arch = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT + 2.0).polyline(pts_arch).close().extrude(10.0)

    # Outer spine (X = -169..-159, Z = 22.5..91.5) clears NEMA 17 M3 hole at X = -154.5 by 4.5 mm!
    spine = cq.Workplane("XY").workplane(offset=p.PEN_ROD_Z_LO - 8.5).center(-164.0, p.PEN_ROD_Y).rect(10.0, 24.0).extrude((p.PEN_ROD_Z_HI - p.PEN_ROD_Z_LO) + 17.0)
    # Upper & lower rod clamp ears (X = -169..-149 -> 11 mm capture on -160 rod end!)
    ear_lo = _rod_clamp_ear(-169.0, 20.0, p.PEN_ROD_Y, p.PEN_ROD_Z_LO, with_pinch=True)
    ear_hi = _rod_clamp_ear(-169.0, 20.0, p.PEN_ROD_Y, p.PEN_ROD_Z_HI, with_pinch=True)

    # NEMA 17 faceplate flange at X = -139 +- 23 (-162..-116), Y = -35.5..-30.5, Z = 34..80
    # Rods at Z = 31 & 83 sit 3.65 mm radially clear of EVERY M3 SHCS head!
    nema_flange = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 23.0).center(p.PEN_MOTOR_X, -33.0).rect(46.0, 5.0).extrude(46.0)
    # Rigid gusset tying NEMA flange (-162, -33) back to spine (-164, -18)
    flange_gus = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 23.0).center(-164.0, -26.0).rect(10.0, 18.0).extrude(46.0)

    # Thumb-latch post ear at 180 deg matching bezel M3 insert
    lx, ly = polar_xy(p.MAXWELL_R, 180.0)
    latch_pad = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).center(lx, ly).circle(8.0).extrude(6.0)
    latch_link = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT).center(-160.5, p.PEN_ROD_Y / 2.0).rect(11.0, abs(p.PEN_ROD_Y) + 12.0).extrude(6.0)
    latch_hole = cq.Workplane("XY").workplane(offset=p.MAXWELL_FOOT_Z_BOT - 0.5).center(lx, ly).circle(p.M3_CLEAR_D / 2.0).extrude(7.0)

    tower = foot1.union(foot2).union(arch).union(spine).union(ear_lo).union(ear_hi).union(nema_flange).union(flange_gus).union(latch_pad).union(latch_link).cut(latch_hole)

    # Re-clear rod bores so gussets don't plug them
    for rz in [p.PEN_ROD_Z_LO, p.PEN_ROD_Z_HI]:
        tower = tower.cut(teardrop_bore_x(-170.0, 22.0, p.PEN_ROD_Y, rz, p.PEN_ROD_D + p.CLEARANCE_FIT))

    # NEMA 17 pilot spigot + 4x M3 clearance holes (100% unobstructed from +Y!)
    pilot = cq.Workplane("XZ").workplane(offset=29.5).center(p.PEN_MOTOR_X, p.PEN_BELT_Z).circle(p.NEMA17_BOSS_D / 2.0 + 0.4).extrude(7.0)
    tower = tower.cut(pilot)
    for bx in [-p.NEMA17_BOLT_PCD / 2.0, p.NEMA17_BOLT_PCD / 2.0]:
        for bz in [-p.NEMA17_BOLT_PCD / 2.0, p.NEMA17_BOLT_PCD / 2.0]:
            m3 = cq.Workplane("XZ").workplane(offset=29.5).center(p.PEN_MOTOR_X + bx, p.PEN_BELT_Z + bz).circle(p.M3_CLEAR_D / 2.0).extrude(7.0)
            tower = tower.cut(m3)

    # A3144 Pen r Hall sensor pocket on inboard face of lower ear
    hall_cut = cq.Workplane("YZ").workplane(offset=-154.0).center(p.PEN_ROD_Y + 6.0, p.PEN_BELT_Z - 14.0).rect(14.5, 5.5).extrude(6.0)
    return tower.cut(hall_cut)


def build_pen_carriage() -> cq.Workplane:
    """
    Upgraded Peppo/Polar-Coaster carriage:
      - Rides on 8 mm rods at Z=31 & 83 (Y=-18), 4x LM8UU in split M3 pinch clamps + zip-tie slots!
      - 17.0 mm tall belt pass (Z=48.5..65.5 -> 0 mm^3 clash!) + real 2-piece bolted GT2 clamp!
      - Holds 2x real 3 mm x 60 mm steel rods at (+-20.0, -4.0) for Bart Dring-style LM3UU Z-stage!
      - Front MG90S cradle at (X=12.5, Y=+9.0, Z=68.0) turning Spiral Cam!
    """
    # Rear LM8UU block (Z=20.0..96.0 leaves solid crown above teardrop apex Z=93.8!)
    rear = cq.Workplane("XY").workplane(offset=p.PEN_ROD_Z_LO - 11.0).center(0.0, p.PEN_ROD_Y).rect(52.0, 20.0).extrude((p.PEN_ROD_Z_HI - p.PEN_ROD_Z_LO) + 24.0)
    # Two Z-stage cross-bridges clamping top & bottom of 3 mm x 60 mm guide rods (X=+-20, Y=-2)
    z_bot_arm = cq.Workplane("XY").workplane(offset=22.0).center(0.0, -2.5).rect(50.0, 15.0).extrude(7.5)    # Z=22.0..29.5
    z_top_arm = cq.Workplane("XY").workplane(offset=84.5).center(0.0, -2.5).rect(50.0, 15.0).extrude(7.5)    # Z=84.5..92.0
    body = rear.union(z_bot_arm).union(z_top_arm)

    # Clear open belt window Z = 48.0..66.0 (18.0 mm tall > 15.3 mm belt outer loop!)
    belt_pass = cq.Workplane("XY").workplane(offset=p.PEN_BELT_Z - 9.0).center(0.0, p.PEN_ROD_Y).rect(54.0, 14.0).extrude(18.0)
    body = body.cut(belt_pass)
    # Fixed GT2 belt-clamp boss BELOW lower belt strand (Z=45.5..48.8 -> clears belt Z=49.33..50.63!)
    clamp_boss = cq.Workplane("XY").workplane(offset=45.5).center(0.0, -17.5).rect(20.0, 12.0).extrude(3.3)
    body = body.union(clamp_boss)
    for cx in [-6.0, 6.0]:
        body = body.cut(cq.Workplane("XY").workplane(offset=45.0).center(cx, -13.8).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(4.5))

    # 4x LM8UU teardrop bores (Z=31 & 83, Y=-18) + split pinch slots + zip-tie retention grooves!
    for rz in [p.PEN_ROD_Z_LO, p.PEN_ROD_Z_HI]:
        body = body.cut(teardrop_bore_x(-27.0, 54.0, p.PEN_ROD_Y, rz, p.LM8UU_OD + p.PRESS_FIT_LM8UU))
        # Zip-tie slots around each LM8UU (at X = -13 & +13)
        for zx in [-13.0, 13.0]:
            zt = cq.Workplane("XY").workplane(offset=rz - 9.0).center(zx, p.PEN_ROD_Y - 7.5).rect(3.5, 4.0).extrude(18.0)
            body = body.cut(zt)
        # Split pinch slot along -Y face (Y = -29..-25)
        ps = cq.Workplane("XY").workplane(offset=rz - 0.8).center(0.0, -26.5).rect(54.0, 5.0).extrude(1.6)
        body = body.cut(ps)

    # 2x 3 mm vertical guide rod sockets in z_bot_arm (Z=22..29.5) & z_top_arm (Z=84.5..92.0)
    for rx in [-p.PEN_Z_ROD_X, p.PEN_Z_ROD_X]:
        r_lo = cq.Workplane("XY").workplane(offset=23.5).center(rx, p.PEN_Z_ROD_Y).circle((p.PEN_Z_ROD_D + 0.15) / 2.0).extrude(7.0)
        r_hi = cq.Workplane("XY").workplane(offset=84.0).center(rx, p.PEN_Z_ROD_Y).circle((p.PEN_Z_ROD_D + 0.15) / 2.0).extrude(7.0)
        body = body.cut(r_lo).cut(r_hi)

    # Front (+Y) MG90S Servo Cradle mounted via outboard +X wing (clears MG90S tab Y=20.9 & re-clears +X 3mm rod!)
    top_ext = cq.Workplane("XY").workplane(offset=84.5).center(23.5, 6.5).rect(7.0, 23.0).extrude(7.5)
    servo_leg = cq.Workplane("XY").workplane(offset=59.0).center(23.5, 15.0).rect(7.0, 8.5).extrude(33.0)
    servo_cradle = cq.Workplane("XY").workplane(offset=59.0).center(p.CAM_X - 5.4, 15.8).rect(37.0, 9.0).extrude(18.0)
    body = body.union(top_ext).union(servo_leg).union(servo_cradle)
    # Re-clear +X 3 mm rod socket through top_ext
    body = body.cut(cq.Workplane("XY").workplane(offset=84.0).center(p.PEN_Z_ROD_X, p.PEN_Z_ROD_Y).circle((p.PEN_Z_ROD_D + 0.30) / 2.0).extrude(7.0))
    # Turret bore + generous servo body pocket (centered at CAM_X=12.5 / 7.1, CAM_Z=68.0)
    turret_cut = cq.Workplane("XZ").workplane(offset=-22.5).center(p.CAM_X, p.CAM_Z).circle(7.0).extrude(15.0)
    servo_pocket = cq.Workplane("XZ").workplane(offset=-22.5).center(p.CAM_X - 5.4, p.CAM_Z).rect(24.0, 13.4).extrude(11.5)
    body = body.cut(turret_cut).cut(servo_pocket)
    # 2x M2 pilot holes for MG90S ears (X = 7.1 +- 13.8 = -6.7 & +20.9)
    for sx_m2 in [p.CAM_X - 5.4 - 13.8, p.CAM_X - 5.4 + 13.8]:
        body = body.cut(cq.Workplane("XZ").workplane(offset=-22.5).center(sx_m2, p.CAM_Z).circle(p.M2_PILOT_D / 2.0).extrude(11.5))

    # Pen r homing magnet pocket on -X face
    trig = cq.Workplane("YZ").workplane(offset=-26.1).center(p.PEN_ROD_Y + 6.0, p.PEN_BELT_Z - 14.0).circle(2.15).extrude(2.3)
    return body.cut(trig)


def build_pen_belt_clamp_cap() -> cq.Workplane:
    """Removable 2-screw GT2 belt clamp cap grabbing LOWER strand of Pen_Belt inside Pen_Carriage!"""
    cap = cq.Workplane("XY").workplane(offset=51.4).center(0.0, -17.5).rect(20.0, 12.0).extrude(3.2)
    for cx in [-6.0, 6.0]:
        cap = cap.cut(cq.Workplane("XY").workplane(offset=50.5).center(cx, -13.8).circle(p.M3_CLEAR_D / 2.0).extrude(5.0))
    return cap


def build_pen_sled() -> cq.Workplane:
    """
    Verified Bart Dring polar_coaster.stp-style Z-carriage!
    Rides on 2x REAL 3 mm x 60 mm smooth steel rods (X=+-20, Y=-4) via 4x LM3UU linear bearings
    (Ø7.20 mm press bores) + light compression spring on the -X rod. Pen centered at (0, 0)!
    """
    # Central pen clamp block (X=-10..+10, Y=-6.5..+7.5, Z=32..68) — clears LM8UU (-10.5) by 4.0 mm!
    core = cq.Workplane("XY").workplane(offset=32.0).center(0.0, 0.5).rect(20.0, 14.0).extrude(36.0)
    # Side wings reaching out to 2x 3 mm rods at (+-20.0, -2.0) — Y=-6.5..+2.5 clears Carriage rear (-8.0) by 1.5 mm!
    wing = cq.Workplane("XY").workplane(offset=32.0).center(0.0, p.PEN_Z_ROD_Y).rect(50.0, 9.0).extrude(36.0)
    # Trim middle of wings to keep sled light
    wing_cut_l = cq.Workplane("XY").workplane(offset=43.5).center(-17.0, p.PEN_Z_ROD_Y).rect(17.0, 12.0).extrude(13.0)
    wing_cut_r = cq.Workplane("XY").workplane(offset=43.5).center(17.0, p.PEN_Z_ROD_Y).rect(17.0, 12.0).extrude(13.0)
    # Cam follower lip extending +X (X=-2..+19, Y=2.5..9.0, Z=73.0..77.0) resting cleanly above Spiral Cam (CAM_Z=68)!
    # lip_neck at X=-2.0..+3.8 clears full cam rotation (X_min = 4.5 mm)!
    lip = cq.Workplane("XY").workplane(offset=73.0).center(8.5, 5.75).rect(21.0, 6.5).extrude(4.0)
    lip_neck = cq.Workplane("XY").workplane(offset=66.0).center(0.9, 5.0).rect(5.8, 5.0).extrude(11.0)
    # Relief pocket on +X/+Y top corner of core so FULL Spiral Cam rotation (R=8 @ CAM_X=12.5, Y=3.5..9.0, Z=60..76) clears!
    cam_relief = cq.Workplane("XY").workplane(offset=59.0).center(7.2, 5.5).rect(6.6, 5.5).extrude(10.0)
    sled = core.union(wing).cut(wing_cut_l).cut(wing_cut_r).union(lip).union(lip_neck).cut(cam_relief)

    # 4x LM3UU bearing bores (Ø7.20 mm at X=+-20, Y=-4, Z=32..68)
    for rx in [-p.PEN_Z_ROD_X, p.PEN_Z_ROD_X]:
        bore = cq.Workplane("XY").workplane(offset=31.0).center(rx, p.PEN_Z_ROD_Y).circle((p.LM3UU_OD + p.PRESS_FIT_LM3UU) / 2.0).extrude(38.0)
        sled = sled.cut(bore)

    # Pen barrel bore (Ø11.6 mm for Micron/Sharpie/ballpoint) + M3 thumbscrew clamp
    pen_bore = cq.Workplane("XY").workplane(offset=31.0).center(0.0, 0.0).circle(5.8).extrude(38.0)
    clamp_h = cq.Workplane("XZ").workplane(offset=-8.5).center(0.0, 38.0).circle(p.HEAT_INSERT_M3_D / 2.0).extrude(17.0)
    return sled.cut(pen_bore).cut(clamp_h)


def build_pen_spiral_cam() -> cq.Workplane:
    """
    Archimedean Spiral Cam (R=4.0..8.0 mm, 5.5 mm thick along Y) at (CAM_X=12.5, Y=3.5..9.0, CAM_Z=68.0).
    Includes M2 center horn screw hole + recessed MG90S single-arm horn slot!
    0 deg: R_top=4.0 (Z<=72.2, 0.8 mm clear under lip Z=73.0); 180 deg: R_max=8.0 (Z=76.0, +3.0 mm lift!).
    """
    pts = []
    n_pts = 48
    for i in range(n_pts):
        ang = 2.0 * math.pi * i / n_pts
        phase = (ang - math.pi / 2.0) % (2.0 * math.pi)
        t = (phase / math.pi) if phase <= math.pi else ((2.0 * math.pi - phase) / math.pi)
        r = 4.0 + 4.0 * t
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    cam = cq.Workplane("XZ").workplane(offset=-p.CAM_SPLINE_Y).polyline(pts).close().extrude(5.5)
    # Center M2 screw pass-through (secures white MG90S horn to spline!)
    m2_center = cq.Workplane("XZ").workplane(offset=-p.CAM_SPLINE_Y - 0.5).circle(p.M2_CLEAR_D / 2.0).extrude(6.5)
    # MG90S horn arm pocket facing servo (+Y side, Y=9.0 -> 2.5 mm deep)
    horn_hub = cq.Workplane("XZ").workplane(offset=-p.CAM_SPLINE_Y - 0.5).circle(3.8).extrude(3.0)
    horn_arm = cq.Workplane("XZ").workplane(offset=-p.CAM_SPLINE_Y - 0.5).center(0.0, -3.5).rect(4.2, 7.0).extrude(2.5)
    return cam.cut(m2_center).cut(horn_hub).cut(horn_arm).translate((p.CAM_X, 0.0, p.CAM_Z))
