"""
Kinematic 3D CAD Animation Simulator for Dual-Mode Polar Plotter.
Renders smooth studio-lit MP4 & GIF animations from the exact STL meshes:
  1. sim_sand_mode.mp4 / .gif   : Stationary dish + translucent disc, spinning Theta_Carrier,
                                  coupled coaxial shaft/pulleys, rolling V-wheels, Magnet_Sled,
                                  8 mm steel ball & live baking-soda spiral groove.
  2. sim_plotter_mode.mp4 / .gif: Docked Peppo vertical-rod Maxwell Pen Bridge, spinning
                                  Coaster_Platter + 95 mm coaster, gliding Pen_Carriage,
                                  bobbing Pen_Sled + pen drawing a live 5-petal rose.
"""
import os
import math
import shutil
import subprocess
import numpy as np
import trimesh
import pyrender
from PIL import Image

import params as p

OUT_DIR = os.path.join(os.path.dirname(__file__), "output")
STL_DIR = os.path.join(OUT_DIR, "stl")
TMP_FRAMES = os.path.join(OUT_DIR, "_anim_frames")


def load_mesh(name, hw=False):
    fn = f"_{name}.stl" if hw else f"{name}.stl"
    return trimesh.load(os.path.join(STL_DIR, fn), force="mesh")


def mat_rot_z(deg, pivot=(0.0, 0.0, 0.0)):
    rad = math.radians(deg)
    c, s = math.cos(rad), math.sin(rad)
    t1 = np.eye(4)
    t1[:3, 3] = [-pivot[0], -pivot[1], -pivot[2]]
    r = np.eye(4)
    r[0, 0], r[0, 1] = c, -s
    r[1, 0], r[1, 1] = s, c
    t2 = np.eye(4)
    t2[:3, 3] = [pivot[0], pivot[1], pivot[2]]
    return t2 @ r @ t1


def mat_trans(x, y, z):
    m = np.eye(4)
    m[0, 3], m[1, 3], m[2, 3] = x, y, z
    return m


def look_at(eye, target, up=np.array([0.0, 0.0, 1.0])):
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    m = np.eye(4)
    m[:3, 0] = r
    m[:3, 1] = u
    m[:3, 2] = -f
    m[:3, 3] = eye
    return m


def make_mat(rgba, metallic=0.18, roughness=0.52):
    return pyrender.MetallicRoughnessMaterial(
        baseColorFactor=rgba,
        metallicFactor=metallic,
        roughnessFactor=roughness,
        alphaMode="BLEND" if rgba[3] < 1.0 else "OPAQUE",
    )


def build_trail_mesh(points_xyz, radius=0.9, z_val=3.2):
    """Build a crisp polyline ribbon/tube mesh for the sand groove or ink trace."""
    if len(points_xyz) < 2:
        return None
    pts = np.array(points_xyz, dtype=np.float64)
    # Build flat ribbon triangles at z_val for fast per-frame update
    verts = []
    faces = []
    for i in range(len(pts)):
        if i < len(pts) - 1:
            d = pts[i + 1][:2] - pts[i][:2]
        else:
            d = pts[i][:2] - pts[i - 1][:2]
        norm = np.linalg.norm(d)
        if norm < 1e-6:
            nx, ny = 0.0, 1.0
        else:
            nx, ny = -d[1] / norm, d[0] / norm
        verts.append([pts[i][0] + nx * radius, pts[i][1] + ny * radius, z_val])
        verts.append([pts[i][0] - nx * radius, pts[i][1] - ny * radius, z_val])
    for i in range(len(pts) - 1):
        v0, v1, v2, v3 = 2 * i, 2 * i + 1, 2 * (i + 1), 2 * (i + 1) + 1
        faces.append([v0, v1, v2])
        faces.append([v1, v3, v2])
    return trimesh.Trimesh(vertices=np.array(verts), faces=np.array(faces), process=False)


def encode_media(frames_dir, out_mp4, out_gif, fps=24):
    subprocess.run(
        [
            "ffmpeg", "-y", "-framerate", str(fps),
            "-i", os.path.join(frames_dir, "frame_%04d.png"),
            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18",
            out_mp4,
        ],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    subprocess.run(
        [
            "ffmpeg", "-y", "-framerate", str(fps),
            "-i", os.path.join(frames_dir, "frame_%04d.png"),
            "-vf", "fps=20,scale=720:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse",
            out_gif,
        ],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )


def render_sand_mode(n_frames=120):
    print("Rendering Sand Mode kinematic animation...")
    fdir = os.path.join(TMP_FRAMES, "sand")
    if os.path.exists(fdir):
        shutil.rmtree(fdir)
    os.makedirs(fdir, exist_ok=True)

    # Load CAD meshes
    m_base_lo = load_mesh("01_Base_Lower")
    m_bezel = load_mesh("02_Base_Upper_Bezel")
    m_carrier = load_mesh("03_Theta_Carrier")
    m_sled = load_mesh("04_Magnet_Sled")
    m_ip = load_mesh("05_VSlot_Idler_Pos")
    m_in = load_mesh("06_VSlot_Idler_Neg")
    m_dish_rim = load_mesh("07_Sand_Dish_Rim")
    m_vslot = load_mesh("HW_VSlot_20x20", hw=True)
    m_shaft = load_mesh("HW_Coaxial_Shaft", hw=True)
    m_disc = load_mesh("HW_Acrylic_Disc", hw=True)
    m_vwheels = load_mesh("HW_POM_VWheels", hw=True)

    # 8 mm carbon-steel ball & glowing N52 magnet visual
    m_ball = trimesh.creation.icosphere(subdivisions=3, radius=4.0)
    m_magnet = trimesh.creation.cylinder(radius=7.5, height=10.0, sections=32)

    # Scene setup
    scene = pyrender.Scene(bg_color=[0.94, 0.95, 0.96, 1.0], ambient_light=[0.42, 0.42, 0.44])
    cam = pyrender.PerspectiveCamera(yfov=math.radians(38.0))
    cam_pose = look_at(np.array([320.0, -320.0, 290.0]), np.array([0.0, 0.0, -10.0]))
    scene.add(cam, pose=cam_pose)
    scene.add(pyrender.DirectionalLight(color=[1.0, 1.0, 1.0], intensity=2.8), pose=cam_pose)
    scene.add(
        pyrender.DirectionalLight(color=[0.9, 0.95, 1.0], intensity=1.2),
        pose=look_at(np.array([-260.0, 220.0, 240.0]), np.array([0.0, 0.0, 0.0])),
    )

    # Stationary nodes
    scene.add(pyrender.Mesh.from_trimesh(m_base_lo, material=make_mat([0.16, 0.18, 0.22, 1.0]), smooth=False))
    scene.add(pyrender.Mesh.from_trimesh(m_bezel, material=make_mat([0.23, 0.25, 0.29, 1.0]), smooth=False))
    scene.add(pyrender.Mesh.from_trimesh(m_dish_rim, material=make_mat([0.88, 0.87, 0.83, 0.45]), smooth=False))
    scene.add(pyrender.Mesh.from_trimesh(m_disc, material=make_mat([0.72, 0.88, 0.95, 0.28]), smooth=False))

    # Dynamic nodes
    n_carrier = scene.add(pyrender.Mesh.from_trimesh(m_carrier, material=make_mat([0.14, 0.46, 0.74, 1.0]), smooth=False))
    n_vslot = scene.add(pyrender.Mesh.from_trimesh(m_vslot, material=make_mat([0.15, 0.15, 0.17, 1.0], metallic=0.6), smooth=False))
    n_ip = scene.add(pyrender.Mesh.from_trimesh(m_ip, material=make_mat([0.85, 0.55, 0.15, 1.0]), smooth=False))
    n_in = scene.add(pyrender.Mesh.from_trimesh(m_in, material=make_mat([0.85, 0.55, 0.15, 1.0]), smooth=False))
    n_sled = scene.add(pyrender.Mesh.from_trimesh(m_sled, material=make_mat([0.92, 0.36, 0.14, 1.0]), smooth=False))
    n_vw = scene.add(pyrender.Mesh.from_trimesh(m_vwheels, material=make_mat([0.12, 0.12, 0.13, 1.0]), smooth=False))
    n_shaft = scene.add(pyrender.Mesh.from_trimesh(m_shaft, material=make_mat([0.80, 0.82, 0.85, 1.0], metallic=0.8), smooth=False))
    n_ball = scene.add(pyrender.Mesh.from_trimesh(m_ball, material=make_mat([0.88, 0.90, 0.93, 1.0], metallic=0.9, roughness=0.2), smooth=True))
    n_mag = scene.add(pyrender.Mesh.from_trimesh(m_magnet, material=make_mat([0.85, 0.20, 0.20, 1.0], metallic=0.7), smooth=True))

    r_renderer = pyrender.OffscreenRenderer(960, 720)
    trail_pts = []
    n_trail = None
    Rp = (20.0 * 2.0) / (2.0 * math.pi)  # 6.366 mm/rad

    for i in range(n_frames):
        u = i / float(n_frames - 1)
        # Full 2-axis Sand Mode demo: 1.5 revolutions drawing a 5-petal polar flower
        # (rapid in-and-out r oscillation between 15 mm and 112 mm while theta rotates!)
        theta_deg = u * 1.5 * 360.0
        theta_rad = math.radians(theta_deg)
        r_mag = 62.0 + 48.0 * math.cos(5.0 * theta_rad)
        sled_x = r_mag - 15.0  # because magnet cup is at X_local = +15.0 on sled

        # Coupled coaxial shaft angle: phi = theta + r / Rp
        phi_deg = theta_deg + math.degrees(sled_x / Rp)

        M_theta = mat_rot_z(theta_deg)
        M_sled = M_theta @ mat_trans(sled_x, 0.0, 0.0)

        scene.set_pose(n_carrier, M_theta)
        scene.set_pose(n_vslot, M_theta)
        scene.set_pose(n_ip, M_theta)
        scene.set_pose(n_in, M_theta)
        scene.set_pose(n_sled, M_sled)
        scene.set_pose(n_vw, M_sled)
        scene.set_pose(n_shaft, mat_rot_z(phi_deg))

        bx = r_mag * math.cos(math.radians(theta_deg))
        by = r_mag * math.sin(math.radians(theta_deg))
        scene.set_pose(n_ball, mat_trans(bx, by, p.DISH_TOP_Z + 4.0))
        scene.set_pose(n_mag, mat_trans(bx, by, -5.0))

        trail_pts.append((bx, by, p.DISH_TOP_Z + 0.3))
        if n_trail is not None:
            scene.remove_node(n_trail)
            n_trail = None
        if len(trail_pts) >= 2:
            tm = build_trail_mesh(trail_pts, radius=1.8, z_val=p.DISH_TOP_Z + 0.35)
            n_trail = scene.add(
                pyrender.Mesh.from_trimesh(tm, material=make_mat([0.96, 0.85, 0.55, 0.90], roughness=0.8), smooth=False)
            )

        color, _ = r_renderer.render(scene)
        Image.fromarray(color).save(os.path.join(fdir, f"frame_{i:04d}.png"))

    r_renderer.delete()
    mp4 = os.path.join(OUT_DIR, "sim_sand_mode.mp4")
    gif = os.path.join(OUT_DIR, "sim_sand_mode.gif")
    encode_media(fdir, mp4, gif, fps=24)
    print(f"Saved Sand Mode animation -> {mp4} & {gif}")


def render_plotter_mode(n_frames=120):
    print("Rendering Plotter Mode kinematic animation...")
    fdir = os.path.join(TMP_FRAMES, "plotter")
    if os.path.exists(fdir):
        shutil.rmtree(fdir)
    os.makedirs(fdir, exist_ok=True)

    m_base_lo = load_mesh("01_Base_Lower")
    m_bezel = load_mesh("02_Base_Upper_Bezel")
    m_carrier = load_mesh("03_Theta_Carrier")
    m_coaster = load_mesh("08_Coaster_Platter")
    m_plug = load_mesh("13_Coaster_Flush_Plug")
    m_b_drv = load_mesh("09_Bridge_Drive_Tower")
    m_b_idl = load_mesh("10_Bridge_Idler_Tower")
    m_pen_car = load_mesh("11_Pen_Carriage")
    m_pen_sled = load_mesh("12_Pen_Sled")
    m_rods = load_mesh("HW_Pen_Rods_8mm", hw=True)
    m_nema_pen = load_mesh("HW_NEMA17_Pen", hw=True)
    m_servo = load_mesh("HW_Z_Servo", hw=True)
    m_belts = load_mesh("HW_Belts_GT2", hw=True)

    # 95 mm coaster disc + black fineliner pen model
    m_coaster_card = trimesh.creation.cylinder(radius=47.5, height=1.5, sections=48)
    m_pen_body = trimesh.creation.cylinder(radius=4.5, height=95.0, sections=24)
    m_pen_tip = trimesh.creation.cone(radius=2.2, height=12.0, sections=24)

    scene = pyrender.Scene(bg_color=[0.94, 0.95, 0.96, 1.0], ambient_light=[0.42, 0.42, 0.44])
    cam = pyrender.PerspectiveCamera(yfov=math.radians(38.0))
    cam_pose = look_at(np.array([310.0, -310.0, 260.0]), np.array([0.0, 0.0, 12.0]))
    scene.add(cam, pose=cam_pose)
    scene.add(pyrender.DirectionalLight(color=[1.0, 1.0, 1.0], intensity=2.8), pose=cam_pose)
    scene.add(
        pyrender.DirectionalLight(color=[0.9, 0.95, 1.0], intensity=1.2),
        pose=look_at(np.array([-260.0, 220.0, 240.0]), np.array([0.0, 0.0, 10.0])),
    )

    # Stationary parts
    for m, rgba in [
        (m_base_lo, [0.16, 0.18, 0.22, 1.0]),
        (m_bezel, [0.23, 0.25, 0.29, 1.0]),
        (m_b_drv, [0.18, 0.20, 0.24, 1.0]),
        (m_b_idl, [0.18, 0.20, 0.24, 1.0]),
        (m_rods, [0.82, 0.84, 0.87, 1.0]),
        (m_nema_pen, [0.12, 0.12, 0.14, 1.0]),
    ]:
        scene.add(pyrender.Mesh.from_trimesh(m, material=make_mat(rgba), smooth=False))

    # Rotating bed nodes
    n_carrier = scene.add(pyrender.Mesh.from_trimesh(m_carrier, material=make_mat([0.14, 0.46, 0.74, 1.0]), smooth=False))
    n_coaster = scene.add(pyrender.Mesh.from_trimesh(m_coaster, material=make_mat([0.18, 0.58, 0.42, 1.0]), smooth=False))
    n_card = scene.add(pyrender.Mesh.from_trimesh(m_coaster_card, material=make_mat([0.97, 0.95, 0.90, 1.0]), smooth=True))

    # Translating pen carriage & sled
    n_pcar = scene.add(pyrender.Mesh.from_trimesh(m_pen_car, material=make_mat([0.92, 0.36, 0.14, 1.0]), smooth=False))
    n_servo = scene.add(pyrender.Mesh.from_trimesh(m_servo, material=make_mat([0.10, 0.32, 0.72, 1.0]), smooth=False))
    n_psled = scene.add(pyrender.Mesh.from_trimesh(m_pen_sled, material=make_mat([0.95, 0.75, 0.20, 1.0]), smooth=False))
    n_pen_b = scene.add(pyrender.Mesh.from_trimesh(m_pen_body, material=make_mat([0.10, 0.10, 0.12, 1.0]), smooth=True))
    n_pen_t = scene.add(pyrender.Mesh.from_trimesh(m_pen_tip, material=make_mat([0.85, 0.20, 0.20, 1.0]), smooth=True))

    # Card top surface Z: recess floor is at 7.0 - 2.5 = 4.5 mm; 1.5 mm coaster -> top = 6.0 mm
    card_z_center = 4.5 + 0.75
    card_top_z = 6.0

    r_renderer = pyrender.OffscreenRenderer(960, 720)
    local_ink_pts = []  # stored in coaster-local coords!
    n_ink = None

    for i in range(n_frames):
        u = i / float(n_frames - 1)
        # Rotate platter 1 full rev (360 deg), trace 5-petal rose (r = 14..40 mm)
        # Plus brief pen-lift demonstration in last 15% of frames
        theta_deg = u * 360.0
        theta_rad = math.radians(theta_deg)
        M_theta = mat_rot_z(theta_deg)

        if u < 0.85:
            u_draw = u / 0.85
            ang_draw = u_draw * 2.0 * math.pi
            theta_deg = u_draw * 360.0
            M_theta = mat_rot_z(theta_deg)
            pen_r = 24.0 + 16.0 * math.cos(5.0 * ang_draw)
            z_lift = 0.0
            # Record point in coaster-local frame (since platter rotates by +theta_deg,
            # world (pen_r, 0) corresponds to coaster-local (-theta_deg)!)
            lx = pen_r * math.cos(-math.radians(theta_deg))
            ly = pen_r * math.sin(-math.radians(theta_deg))
            local_ink_pts.append((lx, ly, card_top_z + 0.25))
        else:
            # Pen lift & rapid move back to r = 0
            u_lift = (u - 0.85) / 0.15
            theta_deg = 360.0
            M_theta = np.eye(4)
            pen_r = 40.0 * (1.0 - u_lift)
            z_lift = 8.0 * math.sin(u_lift * math.pi)

        scene.set_pose(n_carrier, M_theta)
        scene.set_pose(n_coaster, M_theta)
        scene.set_pose(n_card, M_theta @ mat_trans(0.0, 0.0, card_z_center))

        M_car = mat_trans(pen_r, 0.0, 0.0)
        M_sled = mat_trans(pen_r, 0.0, z_lift)
        scene.set_pose(n_pcar, M_car)
        scene.set_pose(n_servo, M_car)
        scene.set_pose(n_psled, M_sled)
        # Pen tip touches card_top_z = 6.0 when z_lift == 0
        # Cone height = 12 (Z = -6..+6 locally -> tip at +6, rotate 180 deg so tip points -Z!)
        M_tip = M_sled @ mat_trans(0.0, 0.0, card_top_z + 6.0) @ mat_rot_z(0) @ np.diag([1, -1, -1, 1])
        scene.set_pose(n_pen_t, M_tip)
        scene.set_pose(n_pen_b, M_sled @ mat_trans(0.0, 0.0, card_top_z + 12.0 + 47.5))

        if n_ink is not None:
            scene.remove_node(n_ink)
            n_ink = None
        if len(local_ink_pts) >= 2:
            # Transform coaster-local ink ribbon by M_theta so it spins WITH the coaster!
            tm = build_trail_mesh(local_ink_pts, radius=0.9, z_val=card_top_z + 0.25)
            n_ink = scene.add(
                pyrender.Mesh.from_trimesh(tm, material=make_mat([0.12, 0.14, 0.22, 1.0], roughness=0.4), smooth=False),
                pose=M_theta,
            )

        color, _ = r_renderer.render(scene)
        Image.fromarray(color).save(os.path.join(fdir, f"frame_{i:04d}.png"))

    r_renderer.delete()
    mp4 = os.path.join(OUT_DIR, "sim_plotter_mode.mp4")
    gif = os.path.join(OUT_DIR, "sim_plotter_mode.gif")
    encode_media(fdir, mp4, gif, fps=24)
    print(f"Saved Plotter Mode animation -> {mp4} & {gif}")


if __name__ == "__main__":
    render_sand_mode(n_frames=120)
    render_plotter_mode(n_frames=120)
    if os.path.exists(TMP_FRAMES):
        shutil.rmtree(TMP_FRAMES)
