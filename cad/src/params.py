"""
Dual-Mode Polar Plotter V2 (Peppo V2 + Coaxial Sisyphus Sand Table)
Master Parametric Configuration — ALL UNITS IN mm, degrees.
Designed for 256 x 256 x 256 mm FDM build plate (0.4 mm nozzle, 0.2 mm layers,
PLA/PETG tolerances per installed 3d-printing / 3d-print / functional-3d-printing skills).
"""
import math

# --- Build Plate Envelope ---
BED_MAX_X = 256.0
BED_MAX_Y = 256.0
BED_MAX_Z = 256.0
BED_SAFE_LIMIT = 248.0      # >= 4 mm margin per side for skirt/brim

# --- FDM Fit & Fastener Tolerances (0.4 mm nozzle, PLA/PETG, hole_comp ~0.2 mm) ---
HOLE_COMP = 0.20            # Generic vertical-hole undersize compensation (diametral)
PRESS_FIT_608 = 0.18        # 608ZZ OD 22.0 -> 22.18 mm pocket (verify w/ coupon)
PRESS_FIT_LM8UU = 0.25      # Split-clamped LM8UU OD 15.0 -> 15.25 mm + M3 pinch
PRESS_FIT_LM3UU = 0.20      # LM3UU OD 7.0 -> 7.20 mm
SLIP_FIT_D = 0.50           # Sliding/drop-in diametral clearance (0.25/side)
LAP_JOINT_CLEAR = 0.25      # Per-side slip clearance on split-ring lap registers
ROT_SHAFT_CLEAR_D = 1.60    # >= 0.75 mm radial clearance for unconstrained rotating shaft in plastic
CLEARANCE_FIT = 0.30        # General-purpose mating clearance

HEAT_INSERT_M3_D = 4.10     # Uncalibrated starting bore (M3x5.7 Ruthex/Voron; verify w/ coupon!)
HEAT_INSERT_M3_BOSS_OD = 9.5
HEAT_INSERT_M5_D = 6.50     # M5 brass insert bore
M2_CLEAR_D = 2.40
M2_PILOT_D = 1.70
M3_CLEAR_D = 3.40
M3_CB_D = 6.10              # M3 SHCS counterbore (actual head 5.5)
M3_CB_H = 3.30
M3_NUT_AF = 5.80            # M3 hex nut trap AF (actual 5.5)
M3_NUT_H = 2.60
M5_CLEAR_D = 5.50           # FDM-compensated M5 clearance
M5_CB_D = 9.30
M5_NUT_AF = 8.30            # M5 hex nut trap AF (actual 8.0)
M5_NUT_H = 4.20
M8_CLEAR_D = 8.40           # Static axle/bolt clearance
ECCENTRIC_5MM_D = 7.20      # OpenBuilds 6 mm eccentric spacer rim (7.12 mm OD)

# --- Bed & Enclosure Envelope (unchanged OD preserves 300 mm V-slot & 144x86 PCB!) ---
BED_ACTIVE_DIA = 280.0      # Physical dish diameter (true motion reaches are listed explicitly below!)
SAND_DISH_ACRYLIC_D = 288.0
SAND_DISH_ACRYLIC_T = 2.0
SAND_DISH_RIM_ID = 282.0
SAND_DISH_RIM_OD = 291.5    # Drops inside 294.0 mm bezel bore (1.25 mm radial gap)
SAND_DISH_RIM_H = 16.0

BEZEL_ID = 294.0
BEZEL_LEDGE_ID = 278.0      # Lip supporting stationary sand dish rim (overlap 6.75 mm)
BEZEL_OD = 334.0            # R = 167.0 mm (4x 90 deg segments -> 167x167 mm footprint!)
HOUSING_OD = 334.0
HOUSING_WALL = 4.0
BASE_R_OUT = HOUSING_OD / 2.0       # 167.0
BASE_R_IN = BASE_R_OUT - HOUSING_WALL  # 163.0

COASTER_PLATEN_D = 288.0
COASTER_PLATEN_T = 6.0
COASTER_RECESS_D = 96.0     # 95 mm coaster + 1.0 mm diametral clearance
COASTER_RECESS_DEPTH = 2.5
COASTER_HUB_D = 140.0       # Single-piece seamless center hub holding 95 mm recess

# --- Z-Stack (Z = 0.0 = TOP of stacked 15x5 mm N52 magnets) ---
MAGNET_D = 15.0
MAGNET_H = 5.0
MAGNET_COUNT = 2
MAGNET_TOP_Z = 0.0
MAGNET_BOT_Z = -MAGNET_H * MAGNET_COUNT  # -10.0

AIR_GAP_Z = 1.20            # 1.2 mm air gap above magnets
DISH_BOT_Z = MAGNET_TOP_Z + AIR_GAP_Z    # +1.20 (acrylic dish rests flat on ledge)
DISH_TOP_Z = DISH_BOT_Z + SAND_DISH_ACRYLIC_T  # +3.20

# Coaster Platter raised to Z=+6.00 (+4.80 mm above bezel ledge) so 2.0 mm underside splice straps
# (+4.00..+6.00) AND full 3.0 mm M3 SHCS heads (+1.00..+4.00) clear Magnet_Sled (Z=0.00) by +1.00 mm!
COASTER_BOT_Z = DISH_BOT_Z + 4.80        # +6.00 (top +12.00; still 5.20 mm inside bezel rim +17.20!)
COASTER_TOP_Z = COASTER_BOT_Z + COASTER_PLATEN_T  # +12.00

# --- Sand Radial Gantry (20x20 Aluminum V-Slot + OpenBuilds Solid V Wheels) ---
VSLOT_W = 20.0
VSLOT_LEN = 300.0
VSLOT_OFFSET_Y = -42.0      # Extrusion spans Y = -52.0 .. -32.0
VSLOT_TOP_Z = -12.0
VSLOT_BOT_Z = VSLOT_TOP_Z - VSLOT_W      # -32.0

# Exact OpenBuilds 20x20 Solid V-Wheel spacing (24 mm OD x 10.23 mm W)
VWHEEL_OFFSET_Y = 19.85     # Center-to-center = 39.70 mm (exact Mini-V spec; eccentric +-0.79 mm!)
VWHEEL_Z_CENTER = -22.0
V_WHEEL_OD = 24.0
V_WHEEL_W = 10.23
V_WHEEL_BORE = 5.0
ECCENTRIC_SPACER_H = 6.35   # Standard 1/4" / 6.35 mm OpenBuilds spacer (add 0.35 shim if using 6.0 mm!)
SLED_PLATE_BOT_Z = VWHEEL_Z_CENTER + V_WHEEL_W / 2.0 + ECCENTRIC_SPACER_H  # -10.535 mm
SLED_PLATE_T = 5.0          # Top at -5.535 mm

# --- Theta Turntable Carrier (flat, bolted quadrants + standalone 60T hub!) ---
THETA_CARRIER_TOP_Z = VSLOT_BOT_Z        # -32.0
THETA_CARRIER_T = 8.0
THETA_CARRIER_BOT_Z = THETA_CARRIER_TOP_Z - THETA_CARRIER_T  # -40.0
THETA_CARRIER_OD = 286.0    # R = 143.0 mm
THETA_HUB_D = 110.0         # Center 1-piece disc holding 608ZZ pockets + 60T hub + omega idlers
THETA_ROLLER_R = 132.0      # 3x perimeter 608ZZ support rollers at 30, 150, 270 deg
THETA_CENTER_B_ANGLES = [90.0, 210.0, 330.0]  # Clears V-slot (Y=-32) by 8.5 mm!
THETA_CENTER_B_R = 25.0     # Outer race touches Ø28 mm col_top (25 - 11 = 14 mm)

# Coaxial Pulleys & Drive (extra 8 mm depth in V2 for M8 nuts, real 16 mm hubs, PCB pins!)
THETA_PULLEY_Z_TOP = -40.0
THETA_PULLEY_H = 9.5        # 6.5 mm belt zone + 1.5 mm bot flange + 1.5 mm clearance
THETA_PULLEY_Z_BOT = -49.5

SPIDER_TOP_Z = -52.0        # Flat bolted spider plate (Z = -58..-52), col_top rises Z = -52..-33
SPIDER_BOT_Z = -58.0

R_PULLEY_Z_TOP = -62.0      # 60T 8 mm aluminum pulley (16 mm total height: Z = -78..-62)
R_PULLEY_Z_BOT = -78.0

BASE_DECK_T = 5.0
MOTOR_THETA_DECK_Z = -63.5  # Plate -68.5..-63.5; Motor 1 body -108.5..-68.5; shaft tip -44.5 (above -49.5!)
MOTOR_R_DECK_Z = -75.0      # Plate -80.0..-75.0; Motor 2 body -120.0..-80.0; shaft tip -56.0
BASE_BOT_Z = -134.0         # Tabletop plane (floor -134..-130; 10 mm clear under Motor R body!)
BASE_BOT_T = 4.0

# --- Standard Bearings & Motors ---
B608_OD = 22.0
B608_ID = 8.0
B608_W = 7.0

LM8UU_OD = 15.0
LM8UU_ID = 8.0
LM8UU_L = 24.0

LM3UU_OD = 7.0              # Verified Bart Dring polar_coaster.stp Z-stage bearing!
LM3UU_ID = 3.0
LM3UU_L = 10.0

PEN_Z_ROD_D = 3.0
PEN_Z_ROD_LEN = 60.0        # Matches polar_coaster.stp 3MM_ROD_60MM!
PEN_Z_ROD_X = 20.0          # Twin rods at (+-20.0, -2.0) clear LM8UU (-10.5) & rear wall (-8.0)!
PEN_Z_ROD_Y = -2.0

NEMA17_W = 42.3
NEMA17_L = 40.0
NEMA17_BOLT_PCD = 31.0
NEMA17_BOSS_D = 22.5
NEMA17_SHAFT_D = 5.0

# --- Exact Verified GT2 (2.0 mm pitch) Belt Math ---
GT2_PITCH = 2.0
# Coaxial Theta & R: 16T -> 60T with standard 200 mm GT2 closed-loop belt
DRIVE_C = 60.37             # Exact: L = 200.00 mm
MOTOR_THETA_XY = (DRIVE_C, 0.0)
MOTOR_R_XY = (-DRIVE_C, 0.0)

# Sand r Carriage: 20T center (0,0) + 2x omega idlers (+-21.5, -0.5, OD 14 mm)
# + 2x 20T end idlers @ (+-139.71, +14.0) -> EXACT L = 610.00 mm GT2!
SAND_R_IDLER_X = 139.71
SAND_R_IDLER_Y = 14.0
SAND_OMG_X = 21.5
SAND_OMG_Y = -0.5
SAND_OMG_R = 7.0
SAND_TENSION_SLOT_HALF = 3.0   # +-3.0 mm -> adjusts belt length 598.1 .. 622.0 mm!

# Coaster Platter Locating Legs (bolt-on, clocked cleanly away from V-slot)
COASTER_LEG_R = 122.0
COASTER_LEG_ANGLES = [30.0, 150.0, 270.0]

# --- Maxwell Kinematic Bridge (3 radial V-grooves on outer bezel) ---
MAXWELL_R = 157.0
MAXWELL_ANGLES = [0.0, 135.0, 225.0]
MAXWELL_BALL_D = 6.0
MAXWELL_Z = DISH_TOP_Z + 14.0          # +17.20 mm top of bezel
# 90 deg V-groove apex at MAXWELL_Z - 4.0 -> ball center at MAXWELL_Z + 0.243 mm
# Foot underside at MAXWELL_Z + 1.20 mm (generous 1.20 mm gap!) -> pocket depth = 3.96 mm!
MAXWELL_FOOT_GAP = 1.20
MAXWELL_FOOT_Z_BOT = MAXWELL_Z + MAXWELL_FOOT_GAP   # +18.40 mm
MAXWELL_BALL_POCKET_DEPTH = 3.96

# --- Split-Ring Clock Angles (keep EVERY seam away from features, bolts & alcove!) ---
BASE_LOWER_SPLITS = [45.0, 135.0, 225.0, 315.0]     # Q0 (45..135) keeps entire rear PCB alcove intact!
BEZEL_SPLITS = [67.5, 157.5, 247.5, 337.5]          # All Maxwell grooves/dock/lift notches >=22.5 deg away!
BOTTOM_SPLITS = [15.0, 105.0, 195.0, 285.0]         # Clocked +15 deg off 0/180/270 perimeter M3 bolts!
THETA_SPLITS = [45.0, 135.0, 225.0, 315.0]
PLATTER_SPLITS = [45.0, 135.0, 225.0, 315.0]
DISH_SPLITS = [45.0, 135.0, 225.0, 315.0]

# --- Unified M3 Splice Strap Spec (36 identical flat straps joining ALL 3 split discs!) ---
SPLICE_HOLE_PITCH = 24.0    # Exact M3 hole-to-hole spacing on every radial & seam joint!
SPLICE_LEN = 36.0
SPLICE_W = 12.0
SPLICE_T = 2.0              # Strong 10 layers @ 0.2 mm; clears Magnet_Sled (+0.4 mm) & PCB pins (+3.8 mm)!
BOTTOM_RADIAL_R_IN = 44.0   # 44 -> 68 mm (24.0 mm exact!)
BOTTOM_SEAM_R = 138.0       # +-4.988 deg -> 24.00 mm chord
THETA_RADIAL_R_IN = 44.0    # 44 -> 68 mm (24.0 mm exact!)
THETA_SEAM_R = 114.0        # +-6.042 deg -> 24.00 mm chord
PLATTER_RADIAL_R_IN = 59.0  # 59 -> 83 mm (24.0 mm exact!)
PLATTER_SEAM_R = 108.0      # +-6.379 deg -> 24.00 mm chord

# --- Overhead Pen Bridge (Vertical Dual-Rod + Exact 610 mm GT2!) ---
PEN_ROD_D = 8.0
PEN_ROD_LEN = 320.0         # X = -160 .. +160 mm
PEN_ROD_Y = -18.0
PEN_ROD_Z_LO = 31.0         # 52 mm vertical spacing -> +3.65 mm clear around NEMA 17 M3 heads!
PEN_ROD_Z_HI = 83.0
PEN_BELT_Z = 57.0           # Exact midpoint between rods
# Exact C = 287.00 mm for 16T -> 20T with 610 mm GT2 belt (L = 610.01 mm!)
PEN_MOTOR_X = -139.0
PEN_IDLER_X = 148.0
PEN_TENSION_SLOT_HALF = 3.5 # +-3.5 mm -> adjusts 603.0 .. 617.0 mm!

# --- Z-Servo (MG90S) & Spiral Cam ---
SERVO_BODY_L = 23.0
SERVO_BODY_W = 12.2
SERVO_BODY_H = 22.8
SERVO_MOUNT_SPAN = 27.6     # Verified MG90S 3MF hole-to-hole
CAM_X = 12.5
CAM_Z = 68.0
CAM_SPLINE_Y = 9.0          # Facing -Y toward pen sled lip at Y = +3.5..+9.0

# --- Actual PCB Coordinates (verified from PolarPlotter_Carrier.kicad_pcb!) ---
PCB_W = 144.0
PCB_H = 86.0
PCB_T = 1.6
PCB_TX = (-72.0, 145.0, -116.0)   # Lowered 4 mm vs V1 -> 5.8 mm clear under pins above Z=-130!
PCB_STANDOFF_XY = [(-67.0, 64.0), (67.0, 64.0), (-67.0, 140.0), (67.0, 140.0)]
PCB_COVER_Z_BOT = -84.0
PCB_COVER_T = 3.0
# Port coordinates shifted by dz = -4.0 mm to match PCB_TX[2] = -116.0
PCB_PORT_PD = (-52.0, -110.4)     # J1 USB-C PD 20V
PCB_PORT_DC = (-34.0, -108.9)     # J2 24V Barrel Jack
PCB_PORT_USB = (47.0, -102.4)     # U1 ESP32-S3 USB-C
PCB_SW_X = [-16.0, -4.0, 8.0]     # Verified SW_PUSH_6mm centers (origin + 3.25 - 72)
PCB_SW_Y = 138.50                 # Vertical +Z top-push switches on PCB!
PCB_SW_TOP_Z = -116.0 + 1.6 + 5.0 # -109.4 mm button cap top
