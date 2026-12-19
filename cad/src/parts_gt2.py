"""
Parametric GT2 Pulley, Bearing, Fastener, Sector-Split, and Teardrop Geometry Helpers.
Produces true toothed B-Rep solids for 3D-printed GT2 pulleys and clamps, plus accurate
COTS hardware reference models (608ZZ, LM8UU, LM3UU, POM V-wheels, 17HS4401 NEMA 17).
"""
import math
import cadquery as cq


def polar_xy(r: float, deg: float):
    rad = math.radians(deg)
    return (r * math.cos(rad), r * math.sin(rad))


def clip_sector(solid: cq.Workplane, r_max: float, a0_deg: float, a1_deg: float, z_min: float, z_max: float) -> cq.Workplane:
    """Intersect solid with a pie-slice sector from a0_deg to a1_deg (CCW)."""
    span = (a1_deg - a0_deg) % 360.0
    if span == 0.0:
        span = 360.0
    n = max(16, int(span / 3.0))
    pts = [(0.0, 0.0)]
    for i in range(n + 1):
        ang = math.radians(a0_deg + span * i / n)
        pts.append((r_max * math.cos(ang), r_max * math.sin(ang)))
    wedge = (
        cq.Workplane("XY")
        .workplane(offset=z_min - 1.0)
        .polyline(pts)
        .close()
        .extrude((z_max - z_min) + 2.0)
    )
    return solid.intersect(wedge)


def teardrop_bore_x(x_start: float, length: float, cy: float, cz: float, dia: float) -> cq.Workplane:
    """Horizontal X-axis bore with 45-deg teardrop roof to eliminate FDM sag."""
    r = dia / 2.0
    circ = cq.Workplane("YZ").workplane(offset=x_start).center(cy, cz).circle(r).extrude(length)
    peak = (
        cq.Workplane("YZ")
        .workplane(offset=x_start)
        .center(cy, cz)
        .polyline([(-r * 0.7071, r * 0.7071), (0.0, r * 1.4142), (r * 0.7071, r * 0.7071)])
        .close()
        .extrude(length)
    )
    return circ.union(peak)


def teardrop_bore_axis(length: float, dia: float) -> cq.Workplane:
    """Canonical teardrop bore along +X centered at Y=0, Z=0, X=0..length (point at +Z)."""
    return teardrop_bore_x(0.0, length, 0.0, 0.0, dia)


def hex_prism_z(af: float, z_bot: float, height: float, cx: float = 0.0, cy: float = 0.0) -> cq.Workplane:
    """Hexagon prism with across-flats = af (for M3/M5 captured nut traps)."""
    circ_d = af / math.cos(math.pi / 6.0)
    return (
        cq.Workplane("XY")
        .workplane(offset=z_bot)
        .center(cx, cy)
        .polygon(6, circ_d)
        .extrude(height)
    )


def build_gt2_pulley_ring(
    teeth: int,
    inner_bore_d: float,
    belt_h: float = 7.0,
    flange_h: float = 1.5,
    flange_add_r: float = 2.2,
    z_bot: float = 0.0,
    top_flange: bool = True,
    bot_flange: bool = True,
) -> cq.Workplane:
    """Build a true GT2 toothed pulley (pitch = 2.0 mm, PLD = 0.254 mm)."""
    pitch = 2.0
    r_pitch = (teeth * pitch) / (2.0 * math.pi)
    r_od = r_pitch - 0.254
    tooth_depth = 0.76
    tooth_w = 1.18

    z_belt_bot = z_bot + (flange_h if bot_flange else 0.0)
    pts = []
    for i in range(teeth):
        a0 = (2.0 * math.pi * i) / teeth
        da_half_groove = (tooth_w / 2.0) / r_od
        da_flat = ((pitch - tooth_w) / 2.0) / r_od
        r_root = r_od - tooth_depth
        for ang, rad in [
            (a0 - da_half_groove - da_flat * 0.4, r_od),
            (a0 - da_half_groove, r_od),
            (a0 - da_half_groove * 0.55, r_root),
            (a0 + da_half_groove * 0.55, r_root),
            (a0 + da_half_groove, r_od),
            (a0 + da_half_groove + da_flat * 0.4, r_od),
        ]:
            pts.append((rad * math.cos(ang), rad * math.sin(ang)))

    solid = cq.Workplane("XY").workplane(offset=z_belt_bot).polyline(pts).close().extrude(belt_h)
    bore_cut = cq.Workplane("XY").workplane(offset=z_belt_bot - 0.5).circle(inner_bore_d / 2.0).extrude(belt_h + 1.0)
    solid = solid.cut(bore_cut)

    if bot_flange:
        f_bot = (
            cq.Workplane("XY")
            .workplane(offset=z_bot)
            .circle(r_od + flange_add_r)
            .circle(inner_bore_d / 2.0)
            .extrude(flange_h)
        )
        solid = solid.union(f_bot)

    if top_flange:
        f_top = (
            cq.Workplane("XY")
            .workplane(offset=z_belt_bot + belt_h)
            .circle(r_od + flange_add_r)
            .circle(inner_bore_d / 2.0)
            .extrude(flange_h)
        )
        solid = solid.union(f_top)

    return solid


def build_bearing_608zz() -> cq.Workplane:
    """Standard 608ZZ ball bearing: 8 ID x 22 OD x 7 W (centered at Z=0)."""
    return cq.Workplane("XY").workplane(offset=-3.5).circle(11.0).circle(4.0).extrude(7.0)


def build_pom_v_wheel() -> cq.Workplane:
    """24 mm OD x 10.23 mm W OpenBuilds Solid POM V-wheel (centered at Z=0)."""
    profile = [
        (2.5, -5.115),
        (9.5, -5.115),
        (12.0, -2.6),
        (12.0, 2.6),
        (9.5, 5.115),
        (2.5, 5.115),
    ]
    return cq.Workplane("XZ").polyline(profile).close().revolve(360.0, (0, 0, 0), (0, 1, 0))


def build_lm8uu() -> cq.Workplane:
    """15 mm OD x 8 mm ID x 24 mm L linear ball bearing (along X, centered at X=0)."""
    return cq.Workplane("YZ").workplane(offset=-12.0).circle(7.5).circle(4.0).extrude(24.0)


def build_lm3uu() -> cq.Workplane:
    """7 mm OD x 3 mm ID x 10 mm L linear ball bearing (along Z, centered at Z=0)."""
    return cq.Workplane("XY").workplane(offset=-5.0).circle(3.5).circle(1.5).extrude(10.0)


def _chamfered_sq_prism(w: float, cham: float, z_bot: float, height: float) -> cq.Workplane:
    hw = w / 2.0
    c = hw - cham
    pts = [(c, -hw), (hw, -c), (hw, c), (c, hw), (-c, hw), (-hw, c), (-hw, -c), (-c, -hw)]
    return cq.Workplane("XY").workplane(offset=z_bot).polyline(pts).close().extrude(height)


def build_nema17_17hs4401(shaft_len: float = 24.0, jst_on_pos_y: bool = True) -> cq.Workplane:
    """Real 17HS4401 NEMA 17 Stepper: faceplate at Z=0, body Z=-40..0, shaft Z=0..+shaft_len."""
    rear_cap = _chamfered_sq_prism(42.3, 3.0, -40.0, 7.0)
    stator = _chamfered_sq_prism(41.6, 3.8, -33.0, 26.0)
    front_cap = _chamfered_sq_prism(42.3, 3.0, -7.0, 7.0)
    boss = cq.Workplane("XY").workplane(offset=0.0).circle(11.0).extrude(2.0)

    shaft = cq.Workplane("XY").workplane(offset=2.0).circle(2.5).extrude(shaft_len - 2.0)
    d_cut = cq.Workplane("XY").workplane(offset=shaft_len - 18.0).center(2.5, 0.0).rect(1.0, 6.0).extrude(18.5)
    motor = rear_cap.union(stator).union(front_cap).union(boss).union(shaft.cut(d_cut))

    for bx in [-15.5, 15.5]:
        for by in [-15.5, 15.5]:
            hole = cq.Workplane("XY").workplane(offset=-4.5).center(bx, by).circle(1.5).extrude(4.6)
            motor = motor.cut(hole)

    if jst_on_pos_y:
        jst = cq.Workplane("XY").workplane(offset=-40.0).center(0.0, 21.15 + 3.0).rect(14.0, 6.0).extrude(8.0)
        motor = motor.union(jst)
    return motor
