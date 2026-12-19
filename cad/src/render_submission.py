"""
High-Resolution Studio Submission Renders (1600x1080) for Dual-Mode Polar Plotter V2.2.
Reflects ALL final fixes: 36x unified M3 splice straps, BOTTOM_SPLITS=[15,105,195,285],
Theta underside M3 heat-set inserts, centered mag_x=0.0 sled, raised Coaster_Platter Z=+6..+12.
"""
import os
import glob
import vtk
from vtk.util import numpy_support
import numpy as np
from PIL import Image, ImageDraw, ImageFont

CAD_DIR = r"c:\Users\manee\Desktop\secondary brain\Projects\fabricate\dual_mode_polar_plotter_cad"
STL_DIR = os.path.join(CAD_DIR, "output", "stl")
SUB_DIR = r"c:\Users\manee\Desktop\secondary brain\Projects\fabricate\dual-mode-plotter\submission"
os.makedirs(SUB_DIR, exist_ok=True)

W, H = 1600, 1080

COLORS = {
    "01_Base_Lower":       (0.22, 0.25, 0.31),
    "02_Base_Upper_Bezel": (0.34, 0.38, 0.45),
    "03_Spider":           (0.28, 0.32, 0.39),
    "04_Motor":            (0.40, 0.44, 0.51),
    "05_Motor":            (0.40, 0.44, 0.51),
    "06_Roller":           (0.48, 0.52, 0.59),
    "07_Theta_60T":        (0.88, 0.58, 0.16),
    "08_Theta_Hub":        (0.18, 0.49, 0.76),
    "09_Theta_Carrier":    (0.20, 0.53, 0.80),
    "10_Theta_Bearing":    (0.90, 0.64, 0.18),
    "11_Magnet_Sled":      (0.92, 0.38, 0.15),
    "12_Sand_Belt":        (0.86, 0.18, 0.18),
    "13_VSlot_Idler":      (0.88, 0.58, 0.16),
    "14_VSlot_Idler":      (0.88, 0.58, 0.16),
    "15_Sand_Dish":        (0.87, 0.86, 0.82),
    "16_Coaster":          (0.20, 0.66, 0.46),
    "17_Coaster":          (0.22, 0.70, 0.50),
    "18_Platter":          (0.18, 0.58, 0.40),
    "19_Coaster":          (0.28, 0.76, 0.54),
    "20_PCB":              (0.32, 0.35, 0.40),
    "21_Lower":            (0.22, 0.25, 0.30),
    "22_Bottom":           (0.24, 0.28, 0.34),
    "23_Bridge":           (0.25, 0.29, 0.35),
    "24_Bridge":           (0.25, 0.29, 0.35),
    "25_Pen_Carriage":     (0.92, 0.38, 0.15),
    "26_Pen_Belt":         (0.86, 0.18, 0.18),
    "27_Pen_Sled":         (0.95, 0.78, 0.20),
    "28_Pen_Spiral":       (0.86, 0.18, 0.18),
    "29_Button":           (0.88, 0.18, 0.18),
    "32_Bottom_Strap":     (0.94, 0.66, 0.14),
    "33_Theta_Strap":      (0.94, 0.66, 0.14),
    "34_Platter_Strap":    (0.94, 0.66, 0.14),
    "HW_NEMA17":           (0.14, 0.14, 0.16),
    "HW_VSlot":            (0.76, 0.79, 0.84),
    "HW_Pen_Rods":         (0.84, 0.87, 0.90),
    "HW_Pen_Z_Rods":       (0.84, 0.87, 0.90),
    "HW_Coaxial":          (0.84, 0.87, 0.90),
    "HW_Pulleys":          (0.80, 0.82, 0.86),
    "HW_Bridge_Pulleys":   (0.80, 0.82, 0.86),
    "HW_608ZZ":            (0.72, 0.75, 0.80),
    "HW_POM":              (0.16, 0.16, 0.18),
    "HW_LM8UU":            (0.72, 0.75, 0.80),
    "HW_LM3UU":            (0.72, 0.75, 0.80),
    "HW_Belt":             (0.09, 0.09, 0.10),
    "HW_Acrylic":          (0.64, 0.88, 0.96),
    "HW_Z_Servo":          (0.12, 0.34, 0.78),
    "HW_Carrier_PCB":      (0.12, 0.46, 0.24),
}


def color_for(name):
    for k, v in COLORS.items():
        if name.startswith(k):
            return v
    return (0.6, 0.6, 0.6)


def load_font(size, bold=False):
    for p in (
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ):
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def make_actor(stl_path, name):
    rd = vtk.vtkSTLReader()
    rd.SetFileName(stl_path)
    rd.Update()
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(rd.GetOutputPort())
    act = vtk.vtkActor()
    act.SetMapper(mapper)
    prop = act.GetProperty()
    prop.SetColor(*color_for(name))
    prop.SetOpacity(0.32 if name == "HW_Acrylic_Disc" else 1.0)
    prop.SetSpecular(0.32)
    prop.SetSpecularPower(26)
    return act


def load_all():
    items = []
    for fn in sorted(glob.glob(os.path.join(STL_DIR, "_ASM_*.stl"))):
        nm = os.path.splitext(os.path.basename(fn))[0].replace("_ASM_", "", 1)
        if nm not in ("30_Splice_Strap_M3", "31_Fit_Test_Coupon"):
            items.append((nm, fn))
    for fn in sorted(glob.glob(os.path.join(STL_DIR, "_HW_*.stl"))):
        nm = os.path.splitext(os.path.basename(fn))[0].lstrip("_")
        items.append((nm, fn))
    return items


def render_shot(all_items, hide_fn, cam_pos, focal, title, subtitle, filename, f_title, f_sub):
    ren = vtk.vtkRenderer()
    ren.GradientBackgroundOn()
    ren.SetBackground(0.95, 0.96, 0.98)
    ren.SetBackground2(0.84, 0.87, 0.91)
    for nm, path in all_items:
        if not hide_fn(nm):
            ren.AddActor(make_actor(path, nm))
    cam = ren.GetActiveCamera()
    cam.SetPosition(*cam_pos)
    cam.SetFocalPoint(*focal)
    cam.SetViewUp(0, 0, 1)
    cam.SetViewAngle(34)
    ren.ResetCameraClippingRange()
    for pos, inten in [((420, -360, 520), 0.92), ((-340, 360, 260), 0.58), ((100, -360, -180), 0.34), ((0, 420, -40), 0.50)]:
        l = vtk.vtkLight(); l.SetPosition(*pos); l.SetIntensity(inten); ren.AddLight(l)

    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(4)
    win.SetSize(W, H)
    win.AddRenderer(ren)
    win.Render()

    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.SetInputBufferTypeToRGB()
    w2i.Update()
    arr = numpy_support.vtk_to_numpy(w2i.GetOutput().GetPointData().GetScalars()).reshape(H, W, 3)
    arr = np.flipud(arr)

    im = Image.fromarray(arr).convert("RGBA")
    ov = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)
    d.rounded_rectangle([28, 24, 860, 108], radius=12, fill=(18, 22, 30, 212), outline=(90, 108, 132, 145), width=1)
    d.text((48, 36), title, fill=(248, 250, 252, 255), font=f_title)
    d.text((48, 72), subtitle, fill=(198, 212, 228, 255), font=f_sub)
    badge_txt = "Dual-Mode Polar Plotter V2.2  |  CAD Verified"
    tb = d.textbbox((0, 0), badge_txt, font=f_sub)
    tw = tb[2] - tb[0]
    d.rounded_rectangle([W - tw - 62, H - 56, W - 28, H - 22], radius=8, fill=(18, 22, 30, 188))
    d.text((W - tw - 45, H - 48), badge_txt, fill=(168, 226, 188, 255), font=f_sub)
    out = Image.alpha_composite(im, ov).convert("RGB")
    out_p = os.path.join(SUB_DIR, filename)
    out.save(out_p, quality=95)
    print(f"Rendered -> {out_p}")
    return out


def main():
    items = load_all()
    f_title = load_font(26, True)
    f_sub = load_font(16, False)

    im1 = render_shot(
        items,
        lambda n: n.startswith(("15_Sand_Dish", "HW_Acrylic")),
        (430, -445, 315), (0, 0, -28),
        "Dual-Mode Polar Plotter V2 — Plotter Mode (Hero)",
        "334 mm OD (256x256 mm split)  |  Platter Z=+6..+12  |  Pen Reach ±108 mm (Ø216 mm)",
        "01_final_render_plotter_mode.png", f_title, f_sub,
    )
    im2 = render_shot(
        items,
        lambda n: n.startswith(("16_Coaster", "17_Coaster", "18_Platter", "19_Coaster", "34_Platter_Strap", "23_Bridge", "24_Bridge", "25_Pen", "26_Pen", "27_Pen", "28_Pen", "HW_Pen", "HW_NEMA17_Pen", "HW_Z_Servo", "HW_LM8UU", "HW_LM3UU", "HW_Belt_Pen", "HW_Bridge_Pulleys")),
        (415, -425, 310), (0, 0, -25),
        "Mode A — Stationary Sand Table (.thr)",
        "288x2 mm acrylic dish  |  Centered mag_x=0.0 sled  |  r = ±102 mm (Ø204 mm symmetric)",
        "02_final_render_sand_mode.png", f_title, f_sub,
    )
    im3 = render_shot(
        items,
        lambda n: not (n.startswith(("01_Base_Lower", "03_Spider", "04_Motor", "05_Motor", "06_Roller", "07_Theta_60T", "21_Lower", "22_Bottom", "32_Bottom_Strap")) or n in ("HW_NEMA17_Theta", "HW_NEMA17_R", "HW_Coaxial_Shaft", "HW_Pulleys_Coaxial", "HW_608ZZ_Coaxial", "HW_608ZZ_Center", "HW_608ZZ_Perimeter", "HW_Belt_Theta", "HW_Belt_R", "HW_Carrier_PCB")),
        (235, -245, 175), (0, 0, -78),
        "Coaxial Drivetrain, 608ZZ Rollers & 12x Bottom Straps",
        "Dual 17HS4401 (200.00 mm GT2 exact)  |  144x86 Carrier PCB  |  BOTTOM_SPLITS=[15,105,195,285]°",
        "03_final_render_coaxial_internals.png", f_title, f_sub,
    )
    im4 = render_shot(
        items,
        lambda n: not (n.startswith(("23_Bridge", "24_Bridge", "25_Pen", "26_Pen", "27_Pen", "28_Pen")) or n in ("HW_Pen_Rods_8mm", "HW_Pen_Z_Rods_3mm", "HW_LM8UU", "HW_LM3UU", "HW_Z_Servo", "HW_NEMA17_Pen", "HW_Bridge_Pulleys", "HW_Belt_Pen")),
        (135, 120, 120), (0, 0, 58),
        "Overhead Pen Bridge & LM3UU Z-Axis Stage",
        "320x8 mm rails (Z=31/83)  |  2x 3x60 mm Z-rods + 4x LM3UU  |  MG90S Spiral Cam (+3.00 mm)",
        "04_final_render_pen_head.png", f_title, f_sub,
    )
    render_shot(
        items,
        lambda n: n.startswith(("02_Base_Upper", "08_Theta", "09_Theta", "10_Theta", "11_Magnet", "12_Sand", "13_VSlot", "14_VSlot", "15_Sand", "16_Coaster", "17_Coaster", "18_Platter", "19_Coaster", "20_PCB", "23_Bridge", "24_Bridge", "25_Pen", "26_Pen", "27_Pen", "28_Pen", "33_Theta", "34_Platter", "HW_Acrylic", "HW_VSlot", "HW_POM", "HW_Pen", "HW_NEMA17_Pen", "HW_Z_Servo", "HW_LM", "HW_Belt_Pen", "HW_Bridge")),
        (0, 310, -72), (0, 130, -108),
        "Rear I/O Alcove & Bell-Crank Buttons",
        "USB-C PD 20V  |  24V Barrel Jack  |  ESP32-S3 USB-C  |  3x 29_Button_Lever -> SW1-SW3",
        "05_final_render_rear_io.png", f_title, f_sub,
    )

    # 2x2 Presentation Overview Sheet (1920 x 1296)
    sw, sh = 960, 648
    sheet = Image.new("RGB", (sw * 2, sh * 2), (24, 28, 36))
    for img, xy in [(im1, (0, 0)), (im2, (sw, 0)), (im3, (0, sh)), (im4, (sw, sh))]:
        sheet.paste(img.resize((sw, sh), Image.Resampling.LANCZOS), xy)
    d = ImageDraw.Draw(sheet)
    d.line([(sw, 0), (sw, sh * 2)], fill=(45, 55, 70), width=3)
    d.line([(0, sh), (sw * 2, sh)], fill=(45, 55, 70), width=3)
    p_sheet = os.path.join(SUB_DIR, "06_final_render_overview_sheet.png")
    sheet.save(p_sheet, quality=95)
    print(f"Rendered -> {p_sheet}")


if __name__ == "__main__":
    main()
