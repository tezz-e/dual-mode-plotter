"""
Dual-Mode Polar Plotter V2 — Side-by-Side Sand & Drawing Kinematic Simulation Video.
Uses REAL V2 CAD meshes + EXACT firmware/include/config.h & motion.cpp coaxial math!
  - Left:  Sand Mode (Theta_Carrier + centered Magnet_Sled + stationary 288 mm Acrylic Dish + .thr spiral trace)
  - Right: Drawing Mode (Coaster_Platter + Pen Bridge + Spiral Cam pen lift + 95 mm coaster mandala trace)
Outputs: output/dual_mode_simulation.mp4, .gif, and inspection keyframes in output/sim_keyframes/
"""
import os
import math
import glob
import shutil
import subprocess
import numpy as np
import vtk
from vtk.util import numpy_support
from PIL import Image, ImageDraw, ImageFont

CAD_DIR = os.path.dirname(__file__)
OUT_DIR = os.path.join(CAD_DIR, "output")
STL_DIR = os.path.join(OUT_DIR, "stl")
FRAMES_DIR = os.path.join(OUT_DIR, "_sim_frames")
KF_DIR = os.path.join(OUT_DIR, "sim_keyframes")

W, H = 1280, 720
FPS = 24
DURATION_S = 16.0
TOTAL_FRAMES = int(FPS * DURATION_S)

# Exact firmware/include/config.h constants
THETA_STEPS_PER_REV = 200.0 * 16.0 * (60.0 / 16.0)   # 12000
THETA_STEPS_PER_RAD = THETA_STEPS_PER_REV / (2.0 * math.pi)
SAND_R_STEPS_PER_MM = THETA_STEPS_PER_REV / 40.0     # 300.0
PEN_R_STEPS_PER_MM = (200.0 * 16.0) / 32.0           # 100.0

COLOR_MAP = {
    "01_Base_Lower":       (0.24, 0.27, 0.33),
    "02_Base_Upper_Bezel": (0.36, 0.40, 0.47),
    "07_Theta_60T":        (0.88, 0.58, 0.16),
    "08_Theta_Hub":        (0.18, 0.50, 0.78),
    "09_Theta_Carrier":    (0.20, 0.54, 0.82),
    "10_Theta_Bearing":    (0.90, 0.64, 0.18),
    "11_Magnet_Sled":      (0.92, 0.38, 0.15),
    "12_Sand_Belt":        (0.86, 0.18, 0.18),
    "13_VSlot_Idler":      (0.88, 0.58, 0.16),
    "14_VSlot_Idler":      (0.88, 0.58, 0.16),
    "15_Sand_Dish":        (0.88, 0.87, 0.82),
    "16_Coaster":          (0.20, 0.66, 0.46),
    "17_Coaster":          (0.22, 0.70, 0.50),
    "18_Platter":          (0.18, 0.58, 0.40),
    "19_Coaster":          (0.28, 0.76, 0.54),
    "23_Bridge":           (0.26, 0.30, 0.36),
    "24_Bridge":           (0.26, 0.30, 0.36),
    "25_Pen_Carriage":     (0.92, 0.38, 0.15),
    "26_Pen_Belt":         (0.86, 0.18, 0.18),
    "27_Pen_Sled":         (0.95, 0.78, 0.20),
    "28_Pen_Spiral":       (0.86, 0.18, 0.18),
    "33_Theta_Strap":      (0.95, 0.68, 0.12),
    "34_Platter_Strap":    (0.95, 0.68, 0.12),
    "HW_NEMA17":           (0.14, 0.14, 0.16),
    "HW_VSlot":            (0.76, 0.79, 0.84),
    "HW_Pen_Rods":         (0.84, 0.87, 0.90),
    "HW_Pen_Z_Rods":       (0.84, 0.87, 0.90),
    "HW_Pulleys":          (0.80, 0.82, 0.86),
    "HW_Bridge_Pulleys":   (0.80, 0.82, 0.86),
    "HW_POM":              (0.16, 0.16, 0.18),
    "HW_LM8UU":            (0.72, 0.75, 0.80),
    "HW_LM3UU":            (0.72, 0.75, 0.80),
    "HW_Belt":             (0.10, 0.10, 0.12),
    "HW_Acrylic":          (0.66, 0.88, 0.96),
    "HW_Z_Servo":          (0.12, 0.34, 0.78),
}


def color_for(nm):
    for k, v in COLOR_MAP.items():
        if nm.startswith(k):
            return v
    return (0.6, 0.6, 0.6)


def load_font(size, bold=False):
    for c in (
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ):
        if os.path.exists(c):
            return ImageFont.truetype(c, size)
    return ImageFont.load_default()


def load_stl_map():
    items = {}
    for fn in sorted(glob.glob(os.path.join(STL_DIR, "_ASM_*.stl"))):
        nm = os.path.splitext(os.path.basename(fn))[0].replace("_ASM_", "", 1)
        if nm in ("30_Splice_Strap_M3", "31_Fit_Test_Coupon"):
            continue
        rd = vtk.vtkSTLReader()
        rd.SetFileName(fn)
        rd.Update()
        items[nm] = rd.GetOutput()
    for fn in sorted(glob.glob(os.path.join(STL_DIR, "_HW_*.stl"))):
        nm = os.path.splitext(os.path.basename(fn))[0].lstrip("_")
        rd = vtk.vtkSTLReader()
        rd.SetFileName(fn)
        rd.Update()
        items[nm] = rd.GetOutput()
    return items


def add_actor(ren, pd, nm, opacity=1.0):
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(pd)
    act = vtk.vtkActor()
    act.SetMapper(mapper)
    act.GetProperty().SetColor(*color_for(nm))
    act.GetProperty().SetOpacity(opacity)
    act.GetProperty().SetSpecular(0.28)
    act.GetProperty().SetSpecularPower(22)
    ren.AddActor(act)
    return act


def add_sphere(ren, radius, color):
    src = vtk.vtkSphereSource()
    src.SetRadius(radius)
    src.SetThetaResolution(24)
    src.SetPhiResolution(24)
    src.Update()
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(src.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.GetProperty().SetColor(*color)
    a.GetProperty().SetSpecular(0.75)
    a.GetProperty().SetSpecularPower(48)
    ren.AddActor(a)
    return a


def set_tx(actor, dx=0.0, dy=0.0, dz=0.0, rot_z_deg=0.0):
    tr = vtk.vtkTransform()
    tr.PostMultiply()
    if dx != 0.0 or dy != 0.0 or dz != 0.0:
        tr.Translate(dx, dy, dz)
    if rot_z_deg != 0.0:
        tr.RotateZ(rot_z_deg)
    actor.SetUserTransform(tr)


def generate_sand_path(n_pts=900):
    """Classic Sisyphus-style 6-lobe harmonic spiral inside r = [0, 100 mm] (within +-102 mm limit)."""
    u = np.linspace(0.0, 1.0, n_pts)
    th = u * 10.0 * 2.0 * math.pi  # 10 revolutions
    r = (12.0 + 86.0 * u) * (0.78 + 0.22 * np.cos(6.0 * th + u * 2.5 * math.pi))
    r = np.clip(r, 0.0, 100.0)
    return th, r


def generate_plotter_path():
    """
    Coaster mandala inside Ø95 mm recess (max R = 44 mm -> DEFAULT_COASTER_RADIUS_MM):
      - Stroke 1 (PEN DOWN): outer Ø84 mm ring
      - Lift -> travel (PEN UP)
      - Stroke 2 (PEN DOWN): 8-petal spirograph star (R=14..40 mm)
      - Lift -> travel (PEN UP)
      - Stroke 3 (PEN DOWN): inner Ø22 mm flower ring
    Returns arrays (th_rad, r_mm, pen_down_bool)
    """
    ths, rs, downs = [], [], []

    def add_seg(th_arr, r_arr, down):
        ths.extend(th_arr.tolist())
        rs.extend(r_arr.tolist())
        downs.extend([down] * len(th_arr))

    # Stroke 1: outer ring R=42
    t1 = np.linspace(0.0, 2.0 * math.pi, 140)
    add_seg(t1, np.full_like(t1, 42.0), True)
    # Pen up transit to start of 8-petal star
    t_u1 = np.linspace(2.0 * math.pi, 2.0 * math.pi, 18)
    add_seg(t_u1, np.linspace(42.0, 39.0, 18), False)
    # Stroke 2: 8-petal rose-star (continuous 2 revs)
    t2 = np.linspace(0.0, 2.0 * math.pi, 320) + 2.0 * math.pi
    r2 = 26.5 + 12.5 * np.cos(8.0 * (t2 - 2.0 * math.pi))
    add_seg(t2, r2, True)
    # Pen up transit inward
    t_u2 = np.linspace(4.0 * math.pi, 4.0 * math.pi, 24)
    add_seg(t_u2, np.linspace(float(r2[-1]), 11.0, 24), False)
    # Stroke 3: inner circle R=11
    t3 = np.linspace(0.0, 2.0 * math.pi, 120) + 4.0 * math.pi
    add_seg(t3, np.full_like(t3, 11.0), True)
    # Final lift
    add_seg(np.array([6.0 * math.pi] * 14), np.full(14, 11.0), False)
    return np.array(ths), np.array(rs), np.array(downs, dtype=bool)


def draw_2d_panels(img_arr, s_th, s_r, s_idx, p_th, p_r, p_dn, p_idx, fonts):
    f_hdr, f_sub, f_mono, f_pill = fonts
    im = Image.fromarray(img_arr).convert("RGBA")
    d = ImageDraw.Draw(im)

    # Subtle divider + top labels over VTK viewports
    d.line([(W // 2, 0), (W // 2, H)], fill=(55, 65, 82, 255), width=2)
    d.line([(0, int(H * 0.56)), (W, int(H * 0.56))], fill=(55, 65, 82, 255), width=2)

    # Top-left & top-right title pills
    d.rounded_rectangle([16, 12, 340, 56], radius=9, fill=(18, 22, 30, 222))
    d.text((28, 17), "MODE A — SAND TABLE (.thr)", fill=(248, 202, 82, 255), font=f_hdr)
    d.text((28, 37), "Centered mag_x=0 | r = ±102 mm (204 mm dia)", fill=(205, 215, 228, 255), font=f_sub)

    d.rounded_rectangle([W // 2 + 16, 12, W // 2 + 372, 56], radius=9, fill=(18, 22, 30, 222))
    d.text((W // 2 + 28, 17), "MODE B — PEN PLOTTER (Coaster)", fill=(92, 224, 168, 255), font=f_hdr)
    d.text((W // 2 + 28, 37), "Platter Z=+6..+12 | Pen ±108 mm | Cam +3.0 mm", fill=(205, 215, 228, 255), font=f_sub)

    # Bottom panel background (crisp dark slate dashboard)
    y0 = int(H * 0.56) + 1
    d.rectangle([0, y0, W // 2 - 1, H], fill=(24, 28, 36, 255))
    d.rectangle([W // 2 + 1, y0, W, H], fill=(24, 28, 36, 255))

    # --- LEFT 2D CANVAS: Stationary Sand Dish (Ø282 mm ID, Ø204 mm active) ---
    sc_cx, sc_cy, sc_R = 165, y0 + 158, 126
    d.ellipse([sc_cx - sc_R, sc_cy - sc_R, sc_cx + sc_R, sc_cy + sc_R], fill=(228, 216, 192, 255), outline=(145, 132, 110, 255), width=3)
    # Active r=102 mm dashed ring
    r_act = int(sc_R * (102.0 / 141.0))
    d.ellipse([sc_cx - r_act, sc_cy - r_act, sc_cx + r_act, sc_cy + r_act], outline=(165, 152, 128, 180), width=1)
    # Draw sand trail
    scale_s = sc_R / 141.0
    if s_idx > 1:
        pts_s = [
            (sc_cx + float(s_r[k] * math.cos(s_th[k])) * scale_s,
             sc_cy - float(s_r[k] * math.sin(s_th[k])) * scale_s)
            for k in range(s_idx + 1)
        ]
        # Groove shadow + highlight
        d.line(pts_s, fill=(168, 150, 118, 255), width=4)
        d.line(pts_s, fill=(244, 236, 218, 255), width=1)
    bx = sc_cx + float(s_r[s_idx] * math.cos(s_th[s_idx])) * scale_s
    by = sc_cy - float(s_r[s_idx] * math.sin(s_th[s_idx])) * scale_s
    d.ellipse([bx - 5, by - 5, bx + 5, by + 5], fill=(195, 204, 216, 255), outline=(70, 76, 86, 255), width=2)

    # Left telemetry column
    th_s = float(s_th[s_idx])
    r_s = float(s_r[s_idx])
    st_th_s = int(round(th_s * THETA_STEPS_PER_RAD))
    st_sr = st_th_s + int(round(r_s * SAND_R_STEPS_PER_MM))
    lx = 324
    d.text((lx, y0 + 26), "SAND KINEMATICS", fill=(248, 202, 82, 255), font=f_hdr)
    d.text((lx, y0 + 54), f"theta  = {math.degrees(th_s) % 360.0:6.1f} deg", fill=(230, 236, 244, 255), font=f_mono)
    d.text((lx, y0 + 78), f"r_mag  = {r_s:6.1f} mm", fill=(230, 236, 244, 255), font=f_mono)
    d.text((lx, y0 + 102), f"stTheta= {st_th_s:7d}", fill=(176, 200, 232, 255), font=f_mono)
    d.text((lx, y0 + 126), f"stSandR= {st_sr:7d}", fill=(246, 174, 120, 255), font=f_mono)
    d.text((lx, y0 + 162), "Coaxial decoupling:", fill=(180, 192, 208, 255), font=f_sub)
    d.text((lx, y0 + 182), "stSandR = stTheta + 300*r", fill=(160, 224, 184, 255), font=f_mono)
    d.text((lx, y0 + 216), "Ball: Ø12 mm steel on", fill=(180, 192, 208, 255), font=f_sub)
    d.text((lx, y0 + 236), "2 mm acrylic (+1.2 mm gap)", fill=(180, 192, 208, 255), font=f_sub)

    # --- RIGHT 2D CANVAS: Coaster Paper Frame (Ø95 mm coaster inside Ø216 mm pen reach) ---
    pc_cx, pc_cy, pc_R = W // 2 + 165, y0 + 158, 126
    # Outer platter Ø288 reference, Ø95 coaster zoomed clearly at R=118!
    d.ellipse([pc_cx - pc_R, pc_cy - pc_R, pc_cx + pc_R, pc_cy + pc_R], fill=(54, 72, 62, 255), outline=(108, 152, 126, 255), width=2)
    r_co = int(pc_R * (47.5 / 54.0))
    d.ellipse([pc_cx - r_co, pc_cy - r_co, pc_cx + r_co, pc_cy + r_co], fill=(246, 243, 232, 255), outline=(186, 170, 140, 255), width=2)
    scale_p = pc_R / 54.0
    # Draw pen strokes in coaster's ROTATING paper frame: (r cos(-th), r sin(-th))
    for k in range(1, p_idx + 1):
        x1 = pc_cx + float(p_r[k - 1] * math.cos(-p_th[k - 1])) * scale_p
        y1 = pc_cy - float(p_r[k - 1] * math.sin(-p_th[k - 1])) * scale_p
        x2 = pc_cx + float(p_r[k] * math.cos(-p_th[k])) * scale_p
        y2 = pc_cy - float(p_r[k] * math.sin(-p_th[k])) * scale_p
        if p_dn[k]:
            d.line([(x1, y1), (x2, y2)], fill=(18, 96, 88, 255), width=3)
        elif k % 2 == 0:
            d.line([(x1, y1), (x2, y2)], fill=(224, 92, 72, 185), width=2)
    px2 = pc_cx + float(p_r[p_idx] * math.cos(-p_th[p_idx])) * scale_p
    py2 = pc_cy - float(p_r[p_idx] * math.sin(-p_th[p_idx])) * scale_p
    is_dn = bool(p_dn[p_idx])
    d.ellipse([px2 - 5, py2 - 5, px2 + 5, py2 + 5], fill=(18, 176, 128, 255) if is_dn else (235, 76, 60, 255), outline=(255, 255, 255, 255), width=2)

    # Right telemetry column
    th_p = float(p_th[p_idx])
    r_p = float(p_r[p_idx])
    st_th_p = int(round(th_p * THETA_STEPS_PER_RAD))
    st_pr = int(round(r_p * PEN_R_STEPS_PER_MM))
    rx = W // 2 + 324
    d.text((rx, y0 + 26), "PLOTTER KINEMATICS", fill=(92, 224, 168, 255), font=f_hdr)
    d.text((rx, y0 + 54), f"theta  = {math.degrees(th_p) % 360.0:6.1f} deg", fill=(230, 236, 244, 255), font=f_mono)
    d.text((rx, y0 + 78), f"r_pen  = {r_p:6.1f} mm", fill=(230, 236, 244, 255), font=f_mono)
    d.text((rx, y0 + 102), f"stTheta= {st_th_p:7d}", fill=(176, 200, 232, 255), font=f_mono)
    d.text((rx, y0 + 126), f"stPenR = {st_pr:7d}", fill=(120, 226, 178, 255), font=f_mono)

    pill_bg = (22, 138, 92, 255) if is_dn else (196, 62, 48, 255)
    pill_txt = "PEN DOWN (Z = 0.0 mm)" if is_dn else "PEN UP   (Z = +3.0 mm)"
    d.rounded_rectangle([rx, y0 + 162, rx + 216, y0 + 190], radius=7, fill=pill_bg)
    d.text((rx + 12, y0 + 168), pill_txt, fill=(255, 255, 255, 255), font=f_pill)
    d.text((rx, y0 + 206), "Coaster view: Ø95 mm zoomed", fill=(180, 192, 208, 255), font=f_sub)
    d.text((rx, y0 + 226), "Red dash = pen-up travel", fill=(224, 132, 118, 255), font=f_sub)
    d.text((rx, y0 + 246), "Platter clears sled SHCS +1.0 mm", fill=(160, 224, 184, 255), font=f_sub)

    return im.convert("RGB")


def main():
    if os.path.exists(FRAMES_DIR):
        shutil.rmtree(FRAMES_DIR)
    os.makedirs(FRAMES_DIR, exist_ok=True)
    if os.path.exists(KF_DIR):
        shutil.rmtree(KF_DIR)
    os.makedirs(KF_DIR, exist_ok=True)

    stls = load_stl_map()

    ren_s = vtk.vtkRenderer()
    ren_s.SetViewport(0.0, 0.44, 0.5, 1.0)
    ren_s.SetBackground(0.94, 0.95, 0.97)
    for pos, inten in [((360, -340, 440), 0.88), ((-260, 280, 220), 0.52), ((0, -240, -160), 0.35)]:
        l = vtk.vtkLight(); l.SetPosition(*pos); l.SetIntensity(inten); ren_s.AddLight(l)

    ren_p = vtk.vtkRenderer()
    ren_p.SetViewport(0.5, 0.44, 1.0, 1.0)
    ren_p.SetBackground(0.94, 0.95, 0.97)
    for pos, inten in [((360, -340, 440), 0.88), ((-260, 280, 220), 0.52), ((0, -240, -160), 0.35)]:
        l = vtk.vtkLight(); l.SetPosition(*pos); l.SetIntensity(inten); ren_p.AddLight(l)

    # Populate Sand Mode viewport (top bezel & dish semi-transparent so moving gantry shines!)
    sand_rot_only = {}
    sand_sled_grp = {}
    for nm, pd in stls.items():
        if nm.startswith(("07_Theta", "08_Theta", "09_Theta", "10_Theta", "13_VSlot", "14_VSlot", "33_Theta_Strap")) or nm in ("HW_VSlot_20x20", "HW_Pulleys_Sand", "HW_Belt_Sand"):
            sand_rot_only[nm] = add_actor(ren_s, pd, nm)
        elif nm.startswith(("11_Magnet", "12_Sand_Belt")) or nm == "HW_POM_VWheels":
            sand_sled_grp[nm] = add_actor(ren_s, pd, nm)
        elif nm.startswith("15_Sand_Dish"):
            add_actor(ren_s, pd, nm, opacity=0.45)
        elif nm == "HW_Acrylic_Disc":
            add_actor(ren_s, pd, nm, opacity=0.22)
        elif nm.startswith(("02_Base_Upper_Bezel",)):
            add_actor(ren_s, pd, nm, opacity=0.35)
    sand_ball = add_sphere(ren_s, 6.0, (0.82, 0.85, 0.90))

    # Populate Plotter Mode viewport
    plot_rot = {}
    plot_car = {}
    plot_sled = {}
    for nm, pd in stls.items():
        if nm.startswith(("01_Base_Lower", "02_Base_Upper_Bezel", "23_Bridge", "24_Bridge")) or nm in ("HW_Pen_Rods_8mm", "HW_NEMA17_Pen", "HW_Bridge_Pulleys", "HW_Belt_Pen"):
            add_actor(ren_p, pd, nm)
        elif nm.startswith(("16_Coaster", "17_Coaster", "18_Platter", "19_Coaster", "34_Platter_Strap")):
            plot_rot[nm] = add_actor(ren_p, pd, nm)
        elif nm.startswith(("25_Pen_Carriage", "26_Pen_Belt", "28_Pen_Spiral")) or nm in ("HW_LM8UU", "HW_Pen_Z_Rods_3mm", "HW_Z_Servo"):
            plot_car[nm] = add_actor(ren_p, pd, nm)
        elif nm.startswith("27_Pen_Sled") or nm == "HW_LM3UU":
            plot_sled[nm] = add_actor(ren_p, pd, nm)
    # Pen stylus indicator sticking down from Z-sled (Z=12..34 -> tip touches coaster top Z=12.0 when dz=0!)
    pen_cyl = vtk.vtkCylinderSource()
    pen_cyl.SetRadius(2.2)
    pen_cyl.SetHeight(24.0)
    pen_cyl.SetResolution(20)
    pen_cyl.Update()
    pm = vtk.vtkPolyDataMapper(); pm.SetInputConnection(pen_cyl.GetOutputPort())
    pen_act = vtk.vtkActor(); pen_act.SetMapper(pm)
    pen_act.GetProperty().SetColor(0.08, 0.42, 0.40)
    ren_p.AddActor(pen_act)

    cam_s = ren_s.GetActiveCamera()
    cam_s.SetViewAngle(38)
    cam_s.SetViewUp(0, 0, 1)
    cam_s.SetPosition(325, -345, 315)
    cam_s.SetFocalPoint(0, 0, -10)

    cam_p = ren_p.GetActiveCamera()
    cam_p.SetViewAngle(38)
    cam_p.SetViewUp(0, 0, 1)
    cam_p.SetPosition(285, -305, 275)
    cam_p.SetFocalPoint(0, 0, 18)

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetSize(W, H)
    win.AddRenderer(ren_s)
    win.AddRenderer(ren_p)

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.SetInputBufferTypeToRGB()

    fonts = (load_font(15, True), load_font(13, False), load_font(15, True), load_font(14, True))
    s_th, s_r = generate_sand_path(TOTAL_FRAMES)
    p_th, p_r, p_dn = generate_plotter_path()
    n_p = len(p_th)

    print(f"Rendering dual-mode simulation ({TOTAL_FRAMES} frames @ {FPS} fps, {W}x{H})...")
    for i in range(TOTAL_FRAMES):
        u = i / float(max(1, TOTAL_FRAMES - 1))
        # Sand mode pose
        th_s_deg = math.degrees(s_th[i])
        r_s_val = float(s_r[i])
        for a in sand_rot_only.values():
            set_tx(a, rot_z_deg=th_s_deg)
        for a in sand_sled_grp.values():
            set_tx(a, dx=r_s_val, rot_z_deg=th_s_deg)
        bx = r_s_val * math.cos(s_th[i])
        by = r_s_val * math.sin(s_th[i])
        set_tx(sand_ball, dx=bx, dy=by, dz=9.2)

        # Plotter mode pose
        pi = min(n_p - 1, int(round(u * (n_p - 1))))
        th_p_deg = math.degrees(p_th[pi])
        r_p_val = float(p_r[pi])
        dz_pen = 0.0 if p_dn[pi] else 3.0
        for a in plot_rot.values():
            set_tx(a, rot_z_deg=th_p_deg)
        for a in plot_car.values():
            set_tx(a, dx=r_p_val)
        for a in plot_sled.values():
            set_tx(a, dx=r_p_val, dz=dz_pen)
        # Pen stylus cylinder (axis along Y by default -> rotate X 90 so along Z!)
        tp = vtk.vtkTransform()
        tp.PostMultiply()
        tp.RotateX(90.0)
        tp.Translate(r_p_val, 0.0, 24.0 + dz_pen)
        pen_act.SetUserTransform(tp)

        ren_s.ResetCameraClippingRange()
        ren_p.ResetCameraClippingRange()
        win.Render()
        w2i.Modified()
        w2i.Update()
        arr = numpy_support.vtk_to_numpy(w2i.GetOutput().GetPointData().GetScalars()).reshape(H, W, 3)
        arr = np.flipud(arr)

        im = draw_2d_panels(arr, s_th, s_r, i, p_th, p_r, p_dn, pi, fonts)
        im.save(os.path.join(FRAMES_DIR, f"frame_{i:04d}.png"))
        if i in (int(TOTAL_FRAMES * 0.35), int(TOTAL_FRAMES * 0.65), TOTAL_FRAMES - 1):
            tag = {int(TOTAL_FRAMES * 0.35): "sim_01_early.png", int(TOTAL_FRAMES * 0.65): "sim_02_mid_penup.png", TOTAL_FRAMES - 1: "sim_03_complete.png"}[i]
            im.save(os.path.join(KF_DIR, tag))

    mp4_out = os.path.join(OUT_DIR, "dual_mode_simulation.mp4")
    gif_out = os.path.join(OUT_DIR, "dual_mode_simulation.gif")
    subprocess.run([
        "ffmpeg", "-y", "-framerate", str(FPS),
        "-i", os.path.join(FRAMES_DIR, "frame_%04d.png"),
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart",
        mp4_out,
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run([
        "ffmpeg", "-y", "-framerate", str(FPS),
        "-i", os.path.join(FRAMES_DIR, "frame_%04d.png"),
        "-vf", "fps=10,scale=760:-1:flags=lanczos,split[s0][s1];[s0]palettegen=max_colors=128[p];[s1][p]paletteuse=dither=bayer",
        gif_out,
    ], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    shutil.rmtree(FRAMES_DIR, ignore_errors=True)
    print(f"DONE -> {mp4_out} ({os.path.getsize(mp4_out)/1e6:.2f} MB)")
    print(f"DONE -> {gif_out} ({os.path.getsize(gif_out)/1e6:.2f} MB)")


if __name__ == "__main__":
    main()
