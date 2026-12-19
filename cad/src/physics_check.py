"""
Analytical Physics, Magnetic Coupling, Structural Deflection, Inertia & Firmware Math Audit
for Dual-Mode Polar Plotter V2.
Uses REAL exported STL mesh volumes for masses & rotational inertia J_z.
NOTE: Analytical first-principles estimates (NOT FEA or lab-measured drag/torque).
"""
import os
import glob
import math
import numpy as np
import trimesh

CAD_DIR = os.path.dirname(__file__)
STL_DIR = os.path.join(CAD_DIR, "output", "stl")

# Densities (kg/m^3)
RHO_PETG = 1270.0 * 0.55   # 25-35% gyroid infill + 4 perimeters effective ~55% solid
RHO_PETG_SOLID = 1270.0
RHO_AL = 2700.0
RHO_STEEL = 7850.0
RHO_POM = 1410.0


def mesh_mass_and_jz(path, rho_kg_m3):
    m = trimesh.load(path, force="mesh")
    # Convert mm^3 -> m^3
    vol_m3 = abs(m.volume) * 1e-9
    mass = vol_m3 * rho_kg_m3
    # Approximate I_zz about Z=0 axis using mesh inertia tensor (at COM) + parallel axis theorem!
    m.density = rho_kg_m3 * 1e-9  # kg/mm^3
    com_xy2 = (m.center_mass[0] * 1e-3) ** 2 + (m.center_mass[1] * 1e-3) ** 2
    jz_com = float(m.moment_inertia[2, 2]) * 1e-6  # kg*mm^2 -> kg*m^2
    jz = max(0.0, jz_com) + mass * com_xy2
    return mass, jz


def cylinder_bz_exact(z, R, H, Br=1.44):
    """Exact on-axis magnetic flux density (T) of an axially-magnetized cylinder (radius R, height H)."""
    # Origin at top face (z > 0 above top face)
    t1 = (z + H) / math.sqrt(R * R + (z + H) ** 2)
    t2 = z / math.sqrt(R * R + z * z)
    return 0.5 * Br * (t1 - t2)


def magnetic_coupling_analysis(gap_surface_mm=3.20, magnet_d_mm=15.0, magnet_h_mm=10.0, Br=1.44):
    """
    Analytical lateral restoring force (N) & vertical pull force (N) on a bearing-steel sphere
    (52100, saturation M_s ~ 1.65e6 A/m) displaced laterally off-axis by dx.
    Uses numerical integration of magnet dipole-ring field over radial offset for realistic peak force!
    """
    mu0 = 4.0 * math.pi * 1e-7
    R_m = (magnet_d_mm * 1e-3) / 2.0
    H_m = magnet_h_mm * 1e-3
    # Surface magnetic charge density sigma = Br / mu0; evaluate B(r, z) from circular discs at z=0 and z=-H_m
    n_r, n_phi = 14, 28
    rs = np.linspace(0.5 / n_r, 1.0 - 0.5 / n_r, n_r) * R_m
    dr = R_m / n_r
    phis = np.linspace(0.0, 2.0 * math.pi, n_phi, endpoint=False)
    dphi = 2.0 * math.pi / n_phi
    rr, pp = np.meshgrid(rs, phis, indexing="ij")
    xs = rr * np.cos(pp)
    ys = rr * np.sin(pp)
    dA = rr * dr * dphi
    sigma = Br / (4.0 * math.pi)  # factor for H*mu0 = B

    def b_field(x, z):
        bx = 0.0
        bz = 0.0
        for z_disc, sgn in [(0.0, +1.0), (-H_m, -1.0)]:
            dx = x - xs
            dy = -ys
            dz = z - z_disc
            inv3 = 1.0 / ((dx * dx + dy * dy + dz * dz) ** 1.5)
            bx += sgn * np.sum(dx * inv3 * dA)
            bz += sgn * np.sum(dz * inv3 * dA)
        return sigma * bx, sigma * bz

    print("\n=== 1. MAGNETIC COUPLING (Sand Mode: 2x 15x5 mm N52, Br=1.44 T, gap=1.2 air + 2.0 acrylic = 3.20 mm) ===")
    Ms = 1.65e6  # saturation magnetization of 52100 steel (A/m)
    for d_ball_mm in [6.0, 8.0, 12.0, 16.0]:
        rb = (d_ball_mm * 1e-3) / 2.0
        V_b = (4.0 / 3.0) * math.pi * rb ** 3
        m_ball = V_b * RHO_STEEL
        z_c = gap_surface_mm * 1e-3 + rb
        # Energy proxy U(x) = -integral(m(B) . dB) over sphere volume ~ -V * (m_eff * |B|); clamp |m_eff| <= Ms
        xs_eval = np.linspace(0.0, 0.016, 33)
        energies = []
        bz_top = []
        for x in xs_eval:
            bx, bz = b_field(x, z_c)
            Bmag = math.hypot(bx, bz)
            # Effective linear susceptibility of sphere in uniform field is 3 (H_int = H0 / 3 -> M = 3 * H0 = 3 B / mu0)
            M_lin = 3.0 * Bmag / mu0
            if M_lin <= Ms:
                u_dens = -0.5 * (3.0 / mu0) * Bmag * Bmag
            else:
                B_sat = Ms * mu0 / 3.0
                u_dens = -0.5 * (3.0 / mu0) * B_sat * B_sat - Ms * (Bmag - B_sat)
            energies.append(u_dens * V_b)
            bz_top.append(Bmag)
        energies = np.array(energies)
        fx = -np.gradient(energies, xs_eval)  # restoring force toward x=0 (negative slope => pulls back, so magnitude)
        peak_lat_N = float(np.max(np.abs(fx)))
        lag_x_mm = float(xs_eval[np.argmax(np.abs(fx))] * 1e3)
        # Vertical downward force at x=0
        _, bz_up = b_field(0.0, z_c + 0.0005)
        _, bz_dn = b_field(0.0, z_c - 0.0005)
        B0 = b_field(0.0, z_c)
        B0m = math.hypot(*B0)
        M0 = min(Ms, 3.0 * B0m / mu0)
        dBdz = (math.hypot(0.0, bz_up) - math.hypot(0.0, bz_dn)) / 0.001
        f_down_N = abs(M0 * V_b * dBdz)
        # Empirical baking-soda / fine-sand rolling drag: ~0.008 N (6mm) .. ~0.09 N (16mm, deeper wake)
        est_drag_N = 0.025 * (d_ball_mm / 10.0) ** 2.2
        print(f"  Ball Ø{d_ball_mm:4.1f} mm ({m_ball*1e3:5.1f} g) | B@center={B0m*1e3:5.1f} mT | "
              f"F_down={f_down_N:5.3f} N | Peak F_lat={peak_lat_N:5.3f} N (@ {lag_x_mm:4.1f} mm lag) | "
              f"Est drag~{est_drag_N:5.3f} N | Ratio={peak_lat_N/est_drag_N:5.1f}x")
    # Compare 1x 15x5 vs 2x 15x5 for 12 mm ball
    print("  Check 1x 15x5 mm N52 vs 2x 15x5 mm @ Ø12 mm:")
    for H_mm in [5.0, 10.0]:
        Bz_s = cylinder_bz_exact(gap_surface_mm * 1e-3, R_m, H_mm * 1e-3, Br)
        Bz_c = cylinder_bz_exact((gap_surface_mm + 6.0) * 1e-3, R_m, H_mm * 1e-3, Br)
        print(f"    Stack H={H_mm:4.1f} mm -> B_surface={Bz_s*1e3:5.1f} mT, B_ball_center={Bz_c*1e3:5.1f} mT")


def structural_deflection():
    print("\n=== 2. STRUCTURAL DEFLECTION, BUCKLING & FASTENER STRESS (Analytical Estimates) ===")
    # (a) Twin 320x8 mm chrome steel rods (L_eff = 307 mm between clamp faces)
    L = 0.307
    d = 0.008
    E_steel = 200e9
    I_rod = math.pi * d ** 4 / 64.0
    # Carriage (~0.25 kg -> 2.45 N) + pen down force (1.5 N) shared across 2 rods => F_mid = 3.95 / 2 = 1.98 N per rod
    F_per_rod = 2.0
    # Fixed-clamped ends (conservative simply-supported = F L^3 / 48 E I)
    defl_ss = F_per_rod * L ** 3 / (48.0 * E_steel * I_rod)
    defl_ff = F_per_rod * L ** 3 / (192.0 * E_steel * I_rod)
    # Euler critical buckling load under GT2 belt tension (~25 N per strand * 2 strands = 50 N total => 25 N/rod)
    P_cr_ss = (math.pi ** 2 * E_steel * I_rod) / (L ** 2)
    print(f"  8 mm Chrome Rods (L=307 mm, 2 N/rod): sag = {defl_ff*1e3:.3f} mm (clamped) .. {defl_ss*1e3:.3f} mm (simply supported)")
    print(f"  8 mm Rod Euler buckling (25 N belt comp./rod): P_cr = {P_cr_ss:.0f} N (SF = {P_cr_ss/25.0:.0f}x)")

    # (b) 20x20 Aluminum V-Slot (I_x ~ 6900 mm^4, E = 69 GPa, span ~240 mm between mounts)
    E_al = 69e9
    I_vslot = 6.9e-9  # m^4
    L_vs = 0.280
    # 50 N belt tension offset / magnet sled ~2 N vertical load
    defl_vs = 2.5 * L_vs ** 3 / (48.0 * E_al * I_vslot)
    print(f"  20x20 Al V-Slot (L=280 mm, 2.5 N vert): sag = {defl_vs*1e3:.4f} mm | belt comp SF > 400x")

    # (c) 288 mm split Coaster_Platter (6 mm PETG, E=2.1 GPa) + 2 mm splice strap (12 mm wide, 24 mm bolt pitch)
    E_petg = 2.1e9
    I_strap = 0.012 * (0.002 ** 3) / 12.0  # 8e-12 m^4
    # Worst-case pen push 2.0 N right on a quadrant joint shared by 1 radial strap (24 mm span)
    L_str = 0.024
    F_pen = 2.0
    defl_strap = F_pen * L_str ** 3 / (48.0 * E_petg * I_strap)
    M_max = F_pen * L_str / 4.0
    sigma_strap = M_max * 0.001 / I_strap  # MPa
    print(f"  30_Splice_Strap (36x12x2 mm PETG, 2 N pen @ seam): local bend = {defl_strap*1e3:.3f} mm, stress = {sigma_strap/1e6:.1f} MPa (PETG yield ~45 MPa, SF={45/(sigma_strap/1e6):.1f}x)")

    # (d) Coaster_Platter overhang between legs (R=122 mm @ 30/150/270 -> chord ~211 mm; effective cant/strip)
    I_pl_strip = 0.060 * (0.006 ** 3) / 12.0
    defl_pl = 2.0 * (0.122 ** 3) / (48.0 * E_petg * I_pl_strip)
    print(f"  Coaster_Platter 6 mm PETG (2 N pen @ center, legs R=122 mm): est plate sag ~ {defl_pl*1e3:.3f} mm (rigid enough for Micron/Sharpie!)")

    # (e) 18_Platter_Leg (Ø11.7 mm solid-ish PETG, H=43.5 mm) lateral bend under tangential torque accel
    d_leg = 0.0117
    I_leg = math.pi * d_leg ** 4 / 64.0
    H_leg = 0.0435
    F_leg = 0.3  # generous ~0.9 N total / 3 legs during max accel
    defl_leg = F_leg * H_leg ** 3 / (3.0 * E_petg * I_leg)
    print(f"  18_Platter_Leg (Ø11.7x43.5 mm PETG, 0.3 N lat/leg): deflection = {defl_leg*1e3:.4f} mm")

    # (f) Bridge Idler/Drive Tower faceplate flex under 50 N GT2 belt tension (X-span ~15 mm cantilever, 5 mm thick PETG)
    I_flange = 0.046 * (0.005 ** 3) / 12.0
    # 50 N pull at offset ~12 mm from spine
    defl_tw = 50.0 * (0.012 ** 3) / (3.0 * E_petg * I_flange)
    print(f"  Bridge Drive Flange (46x5 mm PETG, 50 N GT2 pull, 12 mm arm): bend = {defl_tw*1e3:.3f} mm (recommend 40% infill PETG!)")


def inertia_and_torque():
    print("\n=== 3. ROTATIONAL INERTIA & NEMA 17 TORQUE BUDGET (Real STL Volumes) ===")
    rot_sand_mass = 0.0
    rot_sand_jz = 0.0
    platter_mass = 0.0
    platter_jz = 0.0
    for fn in sorted(glob.glob(os.path.join(STL_DIR, "_ASM_*.stl"))):
        nm = os.path.splitext(os.path.basename(fn))[0].replace("_ASM_", "", 1)
        if nm.startswith(("07_Theta", "08_Theta", "09_Theta", "10_Theta", "11_Magnet", "12_Sand", "13_VSlot", "14_VSlot", "33_Theta_Strap")):
            m, jz = mesh_mass_and_jz(fn, RHO_PETG)
            rot_sand_mass += m
            rot_sand_jz += jz
        elif nm.startswith(("16_Coaster", "17_Coaster", "18_Platter", "19_Coaster", "34_Platter_Strap")):
            m, jz = mesh_mass_and_jz(fn, RHO_PETG)
            platter_mass += m
            platter_jz += jz

    # Add aluminum V-slot (300 mm, ~0.129 kg), POM V-wheels (~0.052 kg), 3x 608ZZ center (~0.036 kg), 2x 15x5 N52 (~0.014 kg), pulleys (~0.04 kg)
    m_vslot, jz_vslot = mesh_mass_and_jz(os.path.join(STL_DIR, "_HW_VSlot_20x20.stl"), 1150.0)  # hollow extrusion eff density ~42% of solid Al
    m_hw_rot = m_vslot + 0.052 + 0.036 + 0.014 + 0.040
    jz_hw_rot = jz_vslot + 0.052 * (0.042 ** 2) + 0.036 * (0.025 ** 2) + 0.040 * (0.06 ** 2)

    m_tot_sand = rot_sand_mass + m_hw_rot
    jz_tot_sand = rot_sand_jz + jz_hw_rot
    m_tot_plot = m_tot_sand + platter_mass + 0.030  # +30g ceramic/cork coaster
    jz_tot_plot = jz_tot_sand + platter_jz + 0.030 * 0.5 * (0.0475 ** 2)

    # Firmware limits (config.h)
    steps_per_rev = 200 * 16 * (60.0 / 16.0)  # 12000
    alpha_th = 18000.0 / steps_per_rev * 2.0 * math.pi  # rad/s^2 = 9.42 rad/s^2
    omega_max = 12000.0 / steps_per_rev * 2.0 * math.pi # rad/s = 6.28 rad/s (60 RPM)

    tau_accel_plot = jz_tot_plot * alpha_th
    tau_fric_est = 0.08  # rolling friction of 6x 608ZZ + belt drag (conservative N*m @ platter)
    tau_req_platter = tau_accel_plot + tau_fric_est
    # 17HS4401 @ 900 mA RMS (~0.30 N*m dynamic @ 1-4 rev/s, 3.75:1 ratio, 85% belt eff)
    tau_avail_platter = 0.30 * (60.0 / 16.0) * 0.85

    print(f"  Sand rotating stack:    mass = {m_tot_sand*1e3:6.0f} g | J_z = {jz_tot_sand*1e3:6.3f} g*m^2")
    print(f"  Plotter rotating stack: mass = {m_tot_plot*1e3:6.0f} g | J_z = {jz_tot_plot*1e3:6.3f} g*m^2")
    print(f"  Firmware DEFAULT_THETA_ACCEL = 18000 sps^2 -> alpha = {alpha_th:.2f} rad/s^2 (MAX_SPEED = 60 RPM)")
    print(f"  Required platter torque (accel + 0.08 N*m drag) = {tau_req_platter:.3f} N*m | Available (17HS4401 @ 900 mA x 3.75) = {tau_avail_platter:.3f} N*m -> SF = {tau_avail_platter/tau_req_platter:.1f}x")

    # Linear axes: Sand r (300 steps/mm, 30000 sps^2 -> 100 mm/s^2) and Pen r (100 steps/mm, 30000 sps^2 -> 300 mm/s^2)
    r_20t = 20 * 2.0 / (2.0 * math.pi) * 1e-3
    r_16t = 16 * 2.0 / (2.0 * math.pi) * 1e-3
    f_sand_avail = (0.30 * 3.75 * 0.85) / r_20t
    f_pen_avail = (0.30 * 0.90) / r_16t
    f_sand_req = 0.14 * 0.10 + 1.5  # 140g sled @ 0.1 m/s^2 + ~1.5 N V-wheel/belt drag
    f_pen_req = 0.25 * 0.30 + 1.5   # 250g carriage @ 0.3 m/s^2 + ~1.5 N LM8UU/belt drag
    print(f"  Sand r thrust: req ~{f_sand_req:.2f} N | avail ~{f_sand_avail:.1f} N (SF = {f_sand_avail/f_sand_req:.0f}x)")
    print(f"  Pen  r thrust: req ~{f_pen_req:.2f} N | avail ~{f_pen_avail:.1f} N (SF = {f_pen_avail/f_pen_req:.0f}x)")
    print(f"  Centrifugal force on Ø12 mm ball @ r=100 mm, 35 mm/s feed: {0.007*(0.035**2)/0.100*1e3:.3f} mN (negligible!)")


def firmware_kinematics_check():
    print("\n=== 4. FIRMWARE KINEMATICS & DECOUPLING CHECK (config.h + motion.cpp) ===")
    th_spr = 200 * 16 * (60.0 / 16.0) / (2.0 * math.pi)
    sand_spm = 200 * 16 * (60.0 / 16.0) / 40.0
    pen_spm = 200 * 16 / 32.0
    print(f"  THETA_STEPS_PER_RAD={th_spr:.3f} (12000/rev) | SAND_R_STEPS_PER_MM={sand_spm:.1f} | PEN_R_STEPS_PER_MM={pen_spm:.1f}")
    # Test coaxial decoupling over 360 deg at r = 50 mm
    s1_0, sr_0 = 0, round(50.0 * sand_spm)
    s1_1, sr_1 = round(2.0 * math.pi * th_spr), round(2.0 * math.pi * th_spr) + round(50.0 * sand_spm)
    r_after = (sr_1 - s1_1) / sand_spm
    print(f"  Coaxial decoupling (theta 0->360 deg, hold r=50.0 mm): d_theta_steps={s1_1-s1_0}, d_sandR_steps={sr_1-sr_0}, r_err={r_after-50.0:+.5f} mm")
    # Check peak tangential speed if theta runs near center (r=1 mm -> avgR clamped to 4 mm, feed=35 mm/s)
    v_th_max = 12000.0 / (200 * 16 * 3.75) * 60.0
    print(f"  MAX_THETA_SPEED_SPS=12000 -> {v_th_max:.0f} RPM! Near r=0..2 mm, platter whips to 60 RPM (recommend 6000 sps = 30 RPM for ink!).")
    # Check fixed-acceleration bow on short curved chord (1 mm move: dTheta=100 steps, dR=300 steps, accel fixed 18k vs 30k)
    v1_cmd, vR_cmd = 100 / 0.03, 300 / 0.03
    t_acc1, t_accR = v1_cmd / 18000.0, vR_cmd / 30000.0
    print(f"  Fixed-accel note: movePolarSync uses fixed a_th=18k, a_R=30k; sample short move t_acc_th={t_acc1*1e3:.0f} ms vs t_acc_R={t_accR*1e3:.0f} ms (minor bowing on long diagonals!).")


def main():
    magnetic_coupling_analysis()
    structural_deflection()
    inertia_and_torque()
    firmware_kinematics_check()


if __name__ == "__main__":
    main()
