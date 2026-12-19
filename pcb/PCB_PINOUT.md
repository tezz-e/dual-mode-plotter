# Dual-Mode Polar Plotter — KiCad 10 Carrier PCB Spec

*MCU:* **`ESP32-S3-DevKitC-1` (N8R16, 44-pin 2×22, `22.86 mm` row pitch)**
*Manufacturing:* **Robu.in Bare 2-Layer FR-4 PCB** (1.6 mm, 1 oz Cu, HASL, 100% Through-Hole hand-solderable w/ female Berg strips & JST-XH headers)
*Board Size:* **`144 × 86 mm`** (4× M3 mounting holes at `(5, 5)`, `(139, 5)`, `(5, 81)`, `(139, 81)` — CAD `X = ±67, Y = 64 & 140`)

---

## 1. Dual Power Architecture (`20V USB-C PD` OR `24V SMPS`)
- **`J_PD20V` (`20V USB-C PD Decoy Trigger`):** Board-edge socket for Robu PD Trigger (`5–20V`, set to `20V`), USB-C port flush with rear edge (`Y = 0`), wired through `D1` (`1N5822` 5A Schottky) → `F1` (`5A` polyfuse/blade) → **`VMOT`** (`20–24V`) + `C_BULK` (`470 µF 35V`).
- **`J_DC24V` (`24V 5A Barrel Jack 5.5×2.1 mm`):** Rear-edge horizontal barrel jack wired through `D2` (`1N5822` 5A Schottky) → `F1` → **`VMOT`**. *(Both inputs are Schottky-ORed; plug in either USB-C PD or 24V SMPS safely with zero back-feed!)*
- **`U_BUCK` (`Mini MP1584 24V→5V/3A`):** Steps `VMOT` down to `5V_BUCK` → `D3` (`1N5819` / `SS34`) → **`+5V`** (`ESP32-S3` `5V` pin, `74AHCT125N`, `WS2812B` rim LEDs, `A3144` Hall power, and high-side MOSFET switch for `Z-Servo`). *Diode `D3` prevents ESP32 USB-C flashing from back-powering the buck.*
- **`+3.3V`:** Supplied by `ESP32-S3-DevKitC-1` onboard LDO (`J1` pin 1/2) for `TMC2208 VIO`, `3× A3144` pull-ups, `SW_DOCK`/`BTN` pull-ups, and spare `I2C` header.

---

## 2. ESP32-S3-DevKitC-1 (N8R16) GPIO Pin Map
> **Protected / Reserved Pins Left Unconnected:** `GPIO35/36/37` (Octal PSRAM), `GPIO19/20` (Native USB), `GPIO43/44` (UART0), `GPIO0/3/45/46` (Strapping), `GPIO38/48` (Onboard RGB).

| Function | ESP32-S3 GPIO | Header Pin | Circuit / Notes |
|---|---|---|---|
| **M1 ($\theta$) STEP** | `GPIO4` | `J1.4` | `FastAccelStepper` pulse |
| **M1 ($\theta$) DIR** | `GPIO5` | `J1.5` | Direction |
| **M1 ($\theta$) UART** | `GPIO6` | `J1.6` | Via `R1 = 1 kΩ` to `U1.PDN_UART` |
| **M2 (`Sand r`) STEP** | `GPIO15` | `J1.8` | `FastAccelStepper` pulse |
| **M2 (`Sand r`) DIR** | `GPIO16` | `J1.9` | Direction |
| **M2 (`Sand r`) UART** | `GPIO17` | `J1.10` | Via `R2 = 1 kΩ` to `U2.PDN_UART` |
| **M3 (`Pen r`) STEP** | `GPIO18` | `J1.11` | `FastAccelStepper` pulse |
| **M3 (`Pen r`) DIR** | `GPIO8` | `J1.12` | Direction |
| **M3 (`Pen r`) UART** | `GPIO9` | `J1.15` | Via `R3 = 1 kΩ` to `U3.PDN_UART` |
| **All Drivers `ENN`** | `GPIO7` | `J1.7` | Shared `TMC2208 EN` w/ `10 kΩ` pull-up to `+3.3V` |
| **Z-Servo PWM** | `GPIO10` | `J1.16` | `50 Hz` LEDC via `330 Ω` series resistor |
| **Z-Servo 5V Gate** | `GPIO11` | `J1.17` | Drives `Q2 (2N3904)` → `Q1 (FQP27P06 P-MOSFET)` high-side `5V_SERVO` |
| **WS2812B LED Data** | `GPIO12` | `J1.18` | Buffered through `U4 (74AHCT125N)` `3.3V→5V` + `330 Ω` |
| **Hall $\theta$ Home** | `GPIO13` | `J1.19` | `A3144` open-collector w/ `10 kΩ` pull-up to `+3.3V` |
| **Hall `Sand r` Home** | `GPIO14` | `J1.20` | `A3144` open-collector w/ `10 kΩ` pull-up to `+3.3V` |
| **Hall `Pen r` Home** | `GPIO1` | `J3.4` | `A3144` open-collector w/ `10 kΩ` pull-up to `+3.3V` |
| **Dock Microswitch** | `GPIO2` | `J3.5` | Bridge detect (`GND` when docked) w/ `10 kΩ` pull-up to `+3.3V` |
| **Button: Home** | `GPIO42` | `J3.6` | Tactile `SW1` to `GND` w/ `10 kΩ` pull-up |
| **Button: Run/Pause** | `GPIO41` | `J3.7` | Tactile `SW2` to `GND` w/ `10 kΩ` pull-up |
| **Button: Mode** | `GPIO40` | `J3.8` | Tactile `SW3` to `GND` w/ `10 kΩ` pull-up |
| **I2C SDA (Spare)** | `GPIO21` | `J3.18` | `J_I2C` pin 3 (`4.7 kΩ` pull-up to `+3.3V`) |
| **I2C SCL (Spare)** | `GPIO47` | `J3.17` | `J_I2C` pin 4 (`4.7 kΩ` pull-up to `+3.3V`) |

---

## 3. Connector & Edge Placement (`144 × 86 mm`, verified from `.kicad_pcb`)
- **Rear Edge (`Y = 0` — faces outer housing alcove `Y = 145`):**
  - `J1` (`PD_20V_Trigger` USB-C PD 20V decoy at `(20, 13)` → CAD `X = -52.0`)
  - `J2` (`24V_5A_Barrel` CUI PJ-063AH horizontal jack at `(38, 2)` → CAD `X = -34.0`)
  - `SW1`, `SW2`, `SW3` (`HOME`, `RUN_PAUSE`, `MODE` vertical `SW_PUSH_6mm` switches at `(52.75/64.75/76.75, 4.25)` → centers CAD `X = -16, -4, +8`, actuated from the rear via `3×` printed `29_Button_Lever` bell-cranks on an `M3` pivot pin!)
  - `U1` (`ESP32-S3-DevKitC-1` at `(119, 40.5)` → CAD `X = +47.0`, USB-C at `Y = 0`, copper-free Wi-Fi antenna keep-out at `Y = 86` internal edge!)
- **Front / Side Edges (internal facing motors & sensors):**
  - Front (`Y = 80`): `J3` (`M1_THETA`), `J4` (`M2_SAND_R`), `J5` (`M3_PEN_R`), `J6` (`Z_SERVO`), `J7` (`WS2812B_RIM`)
  - Left (`X = 5`): `J9` (`HALL_THETA`), `J10` (`HALL_SAND_R`), `J11` (`HALL_PEN_R`), `J12` (`DOCK_SW`)
  - Right (`X = 137`): `J8` (`I2C_SPARE`)
