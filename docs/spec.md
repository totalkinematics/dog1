# dog1 (tkdog) Standalone Quadruped Robot Build Specification

## Source Information Access Statements
- **Source 1 ('I Built a Robot Dog Using... Rope?', https://www.youtube.com/watch?v=8s9TjRz01fo):** Information obtained strictly from transcript, video description, Patreon metadata, and maker documentation (aaedmusa.com/projects/cara) only. Video was not directly watched.
- **Source 2 ('I Built an Even Better Ropebot Dog', https://www.youtube.com/watch?v=GFLa1b1juUo):** Information obtained strictly from transcript, video description, maker documentation (aaedmusa.com/projects/cara2), Google Sheets BOM, Google Drive math derivations via OCR, and Patreon metadata only. Video was not directly watched.

---

## 1. CARA 1.0 (v1) System Breakdown
- **Legs & DOF:** 4 legs, 3 DOF/leg (12 DOF total); coaxial 5-bar linkage (joints a, b) rotated about hip ab/ad axis [[00:04:02], [cara](https://aaedmusa.com/projects/cara)].
- **Actuators:** Eagle Power 8308 90KV pancake BLDC ($80) [[00:04:14]]; 24V (6-12S), 36N40P, 92x29mm, 340g, 1.67 Nm stall [[cara2](https://aaedmusa.com/projects/cara2)]. Clustered on hip/body; zero motor mass on distal links [[00:04:08]].
- **Transmission:** 8:1 capstan [[00:01:20]]; 2mm Dyneema DM20 cord (zero creep) [[00:01:30]]. Small drum drives large drum via cord wrap. Diameter interpolated (7.912:1/8.213:1 to 8.0006:1) for rope centerline [[cara](https://aaedmusa.com/projects/cara)]. Turnbuckle tensioning on big drum. Zero backlash, torque transparency, low inertia, backdrivable, low noise [[00:01:36]].
- **Kinematics & Links:** Coaxial 5-bar linkage; 1:2 link ratio (arbitrary) [[cara2](https://aaedmusa.com/projects/cara2)]. mm lengths: UNKNOWN. Analytical IK/FK [[00:06:03]].
- **Body Frame:** 4 longitudinal CF tubes clamped by leg cores; printed front/rear bracing; split front/rear e-boxes [[00:09:43]].
- **Sensors:** BNO086 9-axis IMU [[cara](https://aaedmusa.com/projects/cara)]; ODrive S1 magnetic encoders (8mm magnets); foot contact sensors: NONE [[cara](https://aaedmusa.com/projects/cara)].
- **Controller & Drivers:** Teensy 4.1 MCU (600MHz) [[00:07:19]]; 12x ODrive S1 FOC ($150 ea, 12-48V, 40A cont/80A peak) [[00:04:48]]; SN65HVD230 CAN; Radiolink T8S 8-ch RC [[cara](https://aaedmusa.com/projects/cara)].
- **Power & Battery:** 24V 3Ah Kobalt battery on Power Wheels adapter; 40A fuse; LM2596 buck (5V MCU) [[cara](https://aaedmusa.com/projects/cara)].
- **Print Material:** PET-CF small drums (100% infill); PC (25% gyroid) links/chassis; TPU 95A feet/handle [[00:09:51]].
- **Bearings & Hardware:** Metric ball bearings (sizes UNKNOWN); M3/M4 fasteners [[cara](https://aaedmusa.com/projects/cara)].
- **Gait & Control:** Trotting gait [[00:13:05]]; cycloidal path via Arduino RAMP [[00:14:05]]. Stall homing [[00:05:34]]. Static balance counter-tilts body; dynamic balance reads IMU on 4-foot stance [[cara](https://aaedmusa.com/projects/cara)].
- **Cost, Size, Mass, Speed:** Cost: ~$3,300 [[cara](https://aaedmusa.com/projects/cara)]. Size: 630.55x456.81x427.51 mm [[cara](https://aaedmusa.com/projects/cara)]. Mass: 31.41 lbs (14.25 kg) [[00:15:52]]. Speed: UNKNOWN (throttled to avoid momentum collapse) [[00:16:02]].
- **Weaknesses Admitted:** High cost ($3.3k, $250/joint); 14.25kg mass snapping links [[00:15:52]]; upper link snapped outdoors [[00:15:06]]; split e-boxes caused long wiring [cara2]; wide stance ('cow/pug') [cara2]; TPU feet wore fast with low traction [cara]; 3Ah battery had low runtime [cara]; slow 90° turning [cara2]; incline balancing oscillated [cara2]; excessive mirrored parts [cara2]; PC warped [cara].
- **License:** Commercial Patreon Shop ($8:1 stand) & Builder Tier [[cara](https://aaedmusa.com/projects/cara)]. No open license.

---

## 2. CARA 2.0 (v2) System Breakdown
- **Legs & DOF:** 4 legs, 3 DOF/leg (12 DOF total); coaxial 5-bar linkage + hip ab/ad capstan [[00:08:16], [cara2](https://aaedmusa.com/projects/cara2)].
- **Actuators:** TYI 5008 BLDC ($18.50) [[cara2](https://aaedmusa.com/projects/cara2), [BOM](https://docs.google.com/spreadsheets/d/1jSxus3ssSIJWVajGfCT4cqnASsr7RNK-/edit?gid=2085259862#gid=2085259862)]. 58.3x38.2mm, 160g, 12N14P. Stock 335KV delta (22t 22AWG, 0.421 Nm) rewound to 90KV star (40t 24AWG, 1.274 Nm) [[00:05:07], [cara2](https://aaedmusa.com/projects/cara2)]. Coaxial hip cluster [[00:08:16]].
- **Transmission:** 9.6:1 capstan (12 Nm peak, 120° ROM) [[00:05:22]]. 1mm Mastrant-M Dyneema DM20 (100kg break, 30kg load), pre-stretched [[cara2](https://aaedmusa.com/projects/cara2)]. Joint cost ~$80 [[00:05:29]].
- **Kinematics & Links:** Coaxial 5-bar linkage, 2:3 link ratio (MATLAB optimized) [[cara2](https://aaedmusa.com/projects/cara2)]. Parameters: upper c, lower d, hip offset e, pivot offset h, foot ball offset m, angle phi [[ik_derivation.pdf](https://drive.google.com/file/d/1dbG5I1noHygT5FD3Mnf14Ke9EaqXffrR/view)]. mm lengths: UNKNOWN.
- **Body Frame:** 100% 3D-printed PLA frame (no CF tubes); top e-box with center battery [[00:11:40]].
- **Sensors:** BNO086 IMU ($34.95) [[cara2](https://aaedmusa.com/projects/cara2)]. AS5047P encoders on XDrive boards with shaft magnets. Foot contact sensors: NONE [[cara2](https://aaedmusa.com/projects/cara2)].
- **Controller & Drivers:** Teensy 4.1 ($49.99) [[00:11:51]]. 12x Makerbase MKS XDrive Mini FOC ($40.99 ea, ODrive 3.6 clone) with Mohammad Murshid custom firmware (`dev-get_iq`) for CAN position/current feedback [[cara2](https://aaedmusa.com/projects/cara2)]. CAN 2.0B bus with 120 ohm terminators [[cara2](https://aaedmusa.com/projects/cara2)].
- **Power & Battery:** 24V 3Ah Kobalt battery ($23.90) on Power Wheels adapter ($13.76); LM2596 buck ($7.99); ~1.0h runtime [[cara2](https://aaedmusa.com/projects/cara2), [BOM](https://docs.google.com/spreadsheets/d/1jSxus3ssSIJWVajGfCT4cqnASsr7RNK-/edit?gid=2085259862#gid=2085259862)].
- **Print Material:** 100% PLA on Bambu A1/X1C [[cara2](https://aaedmusa.com/projects/cara2)].
- **Bearings & Hardware:** 50x (3x8x4), 48x (6x10x3), 12x (12x21x5), 28x (20x27x4), 4x (25x32x4) thin bearings. M3/M4 fasteners, 24x M3 inserts, 265x M3 nuts [[BOM](https://docs.google.com/spreadsheets/d/1jSxus3ssSIJWVajGfCT4cqnASsr7RNK-/edit?gid=2085259862#gid=2085259862)].
- **Feet:** Dunlop double yellow dot squash balls (4x, $19.99) bolted to lower link [[00:08:21]].
- **Gait & Control:** Cycloidal trotting; 12-axis stall homing [[00:13:48]]. 45° tangent stepping for turning [[00:14:29]]. Dynamic balance via CoM shift: X_shift = Z_nom*tan(theta_p), Y_shift = Z_nom*tan(theta_r) [[00:14:16], [dynamic_stability.pdf](https://drive.google.com/file/d/1YRSig2yIAK0B6EjWrIlPg9B_wDCYtYPg/view)].
- **Cost, Size, Mass, Speed:** Cost: $1,414.52 (BOM) / $1,450 (text). Size: 521x353x425 mm. Mass: 18.2 lbs (8.26 kg), 15 lb payload. Speed: 1.8 ft/s (0.55 m/s); jump: 4.5 in (114 mm) [[00:19:47], [cara2](https://aaedmusa.com/projects/cara2)].
- **Weaknesses Admitted:** Rewinding 12 motors (40t 24AWG) was grueling/error-prone [[00:04:56]]; XDrive Mini had broken CAN in stock firmware [[00:09:50]]; Gait bias: identical legs caused asymmetry, veering left constantly; required rebuilding into mirrored pairs [[00:15:48]]; Capstans need tight tolerances, tensioning, pre-stretching ('why capstans aren't used in industry') [cara2]; PLA creeps under tension; lacks foot contact sensors; manual gait lacks RL adaptability [cara2].
- **License:** Commercial Patreon Shop ($25 build guide & CAD) & Builder Tier [[cara2](https://aaedmusa.com/projects/cara2)]. No open license. BOM is Google Sheets (view-only). Murshid firmware is on GitHub under ODrive MIT license.

---

## 3. CARA v1 vs CARA 2.0 Comparison Matrix

| Feature | CARA 1.0 (v1) | CARA 2.0 (v2) | dog1 Selection & Rationale |
| :--- | :--- | :--- | :--- |
| **Cost** | ~$3,300 | $1,414.52 / $1,450 | **v2**: Slashes cost 57%; dog1 keeps <$1,500 target. |
| **Mass** | 31.41 lbs (14.25 kg) | 18.20 lbs (8.26 kg) | **v2**: 42% lower mass reduces link stress and impact shock. |
| **Dimensions** | 630x457x428 mm | 521x353x425 mm | **v2**: Slimmer chassis eliminates wide 'cow/pug' stance. |
| **Frame** | 4x CF tubes + plates | 100% 3D-printed PLA | **v1 for stiffness**, **v2 for integration**. dog1 uses PETG. |
| **Actuators** | Eagle Power 8308 ($80) | Rewound TYI 5008 ($18.50) | **v1 no labor**, **v2 low mass**. dog1 picks stocked low-KV BLDC. |
| **Drivers** | ODrive S1 ($150 ea) | MKS XDrive Mini ($41 ea) | **v2**: Essential for budget. dog1 embeds tested CAN stack. |
| **Capstan** | 8.0:1 (2mm rope) | 9.6:1 (1mm rope) | **v2**: 9.6:1 delivers 12 Nm peak torque and 120° ROM. |
| **Link Ratio** | 1:2 (arbitrary) | 2:3 (optimized) | **v2**: Maximizes workspace ROM without awkward look. |
| **Foot** | 3D-printed TPU 95A | Double yellow squash balls | **v2**: Squash balls offer compliance, impact damping, grip. |
| **E-Box** | Split front & rear | Top center e-box | **v2**: Eliminates long messy harnesses; balances CG. |
| **Turning** | 90° lateral stepping | 45° tangent stepping | **v2**: Turns smoothly along instantaneous turn center. |
| **Stability** | Direct counter-tilt | CoM shift (Z_nom*tan theta) | **v2**: Prevents IMU feedback oscillation loops on slopes. |
| **Polymer** | PC + PET-CF | 100% PLA | **v1**: PET-CF/PETG prevents viscoelastic creep under tension. |

**Review change, 2026-12-01 / 2026-12-07:** with the motor the owner chose (MAD 5008 EEE 170 KV, decisions D33), dog1's
joints are limited to **9.4 Nm**, the motor's tested 20.6 A through the 9.6:1 capstan, not the 12 Nm above
(decisions D39). Section 4.5's budget (a 3 Ah pack, a Pi Zero 2 W) is also superseded: D2, D35 and
`bom/bom.csv`. The VL53L1X range rate and latency below (50 Hz / <30 ms) are superseded by D59:
**25 Hz (40 ms period) with a 33 ms timing budget in Short distance mode** (~73 ms worst-case latency; +23 mm at 0.6 m/s; ST datasheet: 135 cm vs 73 cm Long in strong ambient light on an 88% white target at 100 ms / 16x16 SPADs; outdoor range at 33 ms / 8x8 ROI / dark ground is verified in `docs/calibration.md` section 6).

---

## 4. dog1 Baseline Architecture and Perception System

dog1 uses CARA 2.0 kinematics/dimensions as baseline, restores v1 creep-resistant materials and firmware robustness, eliminates manual motor rewinding, enforces bilateral leg symmetry, and incorporates a complete multi-tier perception subsystem.

### 4.1 Subsystem Design Choices & Justifications
1. **Perception & Compute Subsystem (New Requirement):**
   - **Companion SBC ($15.00):** Raspberry Pi Zero 2 W (quad-core ARM, 16g). Teensy 4.1 executes 1kHz motor CAN loops and IK, but lacks video encoders, CSI, and streaming bandwidth. Pi Zero 2 W streams video and handles vision, linking to Teensy via 460.8k baud UART/USB.
   - **Forward Camera ($35.00):** Raspberry Pi Camera Module 3 Wide (12MP Sony IMX708, 120° diagonal FOV, autofocus, HDR). Connects via 15-pin CSI to Pi Zero 2 W. Streams 720p30 H.264/WebRTC to control app.
   - **Forward Range Sensor ($8.95):** VL53L1X ToF distance sensor (Short distance mode: 1.36 m dark / 1.35 m bright ambient, 25Hz / 40ms period, 33ms timing budget, 27° FOV; originally 50Hz / <30ms latency / Long mode, superseded by D59). Connects via I2C to Teensy 4.1 for reactive emergency obstacle stops (~73ms worst-case latency) independent of video frame rate.
   - **Foot Contact Sensing ($15.80):** Hybrid strategy: (a) Teensy CAN current monitoring (I_q torque spike); (b) Interlink FSR402 resistors in squash ball mounts for ground pressure, preventing swing-phase stumbling.
   - **IMU ($34.95):** SparkFun BNO086 9-axis sensor over SPI at 400Hz to Teensy 4.1 for drift-free quaternion orientation and CoM shift dynamic balance.
   - **Joint Position:** 12x AS5047P 14-bit magnetic absolute encoders on XDrive boards reading 8mm diametric neodymium magnets.
2. **Leg Kinematics (Mirrored Symmetry):** Coaxial 5-bar linkage with 2:3 link ratio (c=120mm, d=180mm). Enforces bilateral symmetry: Front-Left/Rear-Left and Front-Right/Rear-Right are mirrored CAD parts, completely eliminating the v2 veering bug.
3. **Capstan Transmission ($19.00):** 9.6:1 ratio (D_eff,small=14.5mm, D_eff,large=139.2mm). 1mm Dyneema DM20 cord, pre-stretched under 20kg for 24h. Integrated M3 tensioning jackscrews on large drums enable calibrated Allen-key adjustment.
4. **Actuators ($294.00):** Stocked low-KV pancake motors: Sunnysky V5208 130KV or FlashHobby D5010 150KV ($24.50 ea, 1.3–1.6 Nm stall). Eliminates 40h manual rewinding.
5. **Drivers & Power ($589.10):** 12x Makerbase MKS XDrive Mini ($40.99 ea) with pre-flashed Murshid CAN firmware. Teensy 4.1 ($49.99) master controller. 24V 3Ah Kobalt battery ($23.90) with Power Wheels adapter ($13.76). LM2596 buck (5V 3A) for Teensy, Pi Zero 2 W, camera, and sensors.
6. **Print Materials ($75.00):** PETG / PET-CF for capstan small drums, motor mounts, and 5-bar links to prevent viscoelastic creep under rope tension; Tough PLA (PLA+) for chassis frame and top e-box.

### 4.2 Parts Budget & BOM Estimate

| Subsystem | Part Description | Qty | Unit ($) | Ext ($) | Sourcing |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Perception** | RPi Camera Module 3 Wide (CSI) | 1 | $35.00 | $35.00 | PiShop / Adafruit |
| **Compute SBC**| Raspberry Pi Zero 2 W (Vision) | 1 | $15.00 | $15.00 | Raspberry Pi Direct |
| **Obstacle ToF**| VL53L1X ToF Distance Sensor (4m) | 1 | $8.95 | $8.95 | SparkFun / Adafruit |
| **Foot Sensors**| Interlink FSR402 Force Resistors | 4 | $3.95 | $15.80 | Adafruit / DigiKey |
| **IMU** | SparkFun VR IMU (BNO086 SPI) | 1 | $34.95 | $34.95 | SparkFun |
| **Actuators** | Low-KV BLDC (5010/5208 130KV) | 12 | $24.50 | $294.00 | FlashHobby / Sunnysky |
| **FOC Drivers** | MKS XDrive Mini (AS5047P) | 12 | $40.99 | $491.88 | Makerbase / AliExpress |
| **Controller** | PJRC Teensy 4.1 ARM Cortex-M7 | 1 | $49.99 | $49.99 | PJRC / SparkFun |
| **CAN Bus** | SN65HVD230 3.3V CAN Board | 1 | $7.58 | $7.58 | Waveshare / Amazon |
| **Battery/Power**| Kobalt 24V 3Ah Li-Ion + Charger | 1 | $59.65 | $59.65 | Lowe's / Amazon |
| **Regulators** | LM2596 5V 3A Buck + Switch/Fuse | 1 | $18.98 | $18.98 | Amazon |
| **Feet** | Dunlop Squash Balls (Yellow Dot) | 4 | $5.00 | $19.99 | Dunlop / Amazon |
| **Rope** | 1mm Dyneema DM20 (Mastrant 31m) | 1 | $19.00 | $19.00 | Mastrant / Rigging |
| **Filament** | PETG (links/drums) + PLA+ (body)| 5 kg | $15.00 | $75.00 | Polymaker / Bambu |
| **Bearings** | Thin Radial Ball Bearings (142pc)| 1 kit| $132.19 | $132.19 | FastEddy / Amazon |
| **Fasteners** | Metric Screws, Nuts, Heat Inserts | 1 lot| $85.00 | $85.00 | McMaster / Amazon |
| **Wiring & RC**| 16/24 AWG Wire, XT60, T8S RC Kit | 1 lot| $114.99 | $114.99 | RadioLink / Amazon |
| **TOTAL** | **All-Inclusive dog1 System Cost**| | | **$1,478.95**| *Justified < $1,500* |

**Owner change, 2026-11-18:** the budget is now $2,200 (decisions D34). The table above is the original estimate.

### 4.3 Joint, Actuator, and Sensor Map

| Node / Device | Bus / Port | Protocol | Role / Function | Range / Specs |
| :--- | :--- | :--- | :--- | :--- |
| `FL/FR/BL/BR_ABAD` | CAN (IDs 1,4,7,10) | ODrive CAN | Hip Ab/Ad (4 legs) | -30° to +30° |
| `FL/FR/BL/BR_JOINT_A`| CAN (IDs 2,5,8,11) | ODrive CAN | Upper Link Drive (4 legs) | -60° to +60° |
| `FL/FR/BL/BR_JOINT_B`| CAN (IDs 3,6,9,12) | ODrive CAN | Lower Link Drive (4 legs) | -60° to +60° |
| `CAM_FRONT` | MIPI CSI-2 | V4L2 | RPi Cam 3 Wide forward video | 120° FOV, 720p30 |
| `SBC_PI_ZERO` | UART / USB | SLIP | Teensy telemetry & app bridge| 460.8k baud |
| `TOF_RANGE` | Teensy I2C0 | I2C (400k) | VL53L1X obstacle distance | 0.04m-4.0m, 25Hz / 33ms budget (50Hz superseded by D59) |
| `IMU_BNO086` | Teensy SPI0 | SPI (3M) | 9-axis posture quaternion | R/P/Y @ 400Hz |
| `FOOT_FSR_FL..BR`| Teensy ADC0-3 | Analog | Foot ground reaction force | 0.1N-20N contact |
| `ENCODER_1-12` | XDrive Onboard| SPI (AS5047P)| 14-bit motor angle feedback | 360° absolute |

### 4.4 Wiring Topology
- **Power:** 24V battery -> 40A fuse -> toggle switch -> star bus -> 16 AWG drops to 12x XDrives.
- **Logic:** 24V -> LM2596 buck -> 5V 3A rail powering Teensy 4.1, Pi Zero 2 W, camera. Teensy 3.3V powers BNO086, CAN board, VL53L1X.
- **CAN Bus:** Teensy CAN3 -> SN65HVD230 -> daisy-chained to 12 XDrives with 120 ohm terminators at each end (60 ohm net).
- **Perception:** Cam 3 Wide -> CSI ribbon -> Pi Zero 2 W. Pi Zero 2 W UART -> Teensy Serial1. VL53L1X I2C -> Teensy I2C0. FSRs -> Teensy ADC.

### 4.5 Power and Runtime Budget
- **Logic Power:** Teensy (0.6W) + Pi Zero 2 W + Cam 3 (2.5W) + IMU/ToF (0.2W) + 12x XDrive logic (11.5W) = **14.8 W**.
- **Trotting Power:** 12 motors trotting (2.9A @ 24V) = 69.6 W. Total nominal = **84.4 W**.
- **Peak Dynamic Power:** Jump/recovery burst (up to 25A @ 24V) = **600 W** (<1.0s).
- **Battery Energy:** 24V nominal x 3.0Ah = **72.0 Wh**.
- **Runtime:** Continuous trotting: 72.0Wh / 84.4W approx **0.85 hours** (51 min). Mixed duty: **~1.3 hours**.

### 4.6 Key CAD Dimensions and Named Parameters

```python
# cad/parameters.py - Master CAD & Perception Parameters
LEG_UPPER_LINK_C = 120.0       # c: Upper link length (mm)
LEG_LOWER_LINK_D = 180.0       # d: Lower link length (mm) [c/d = 2:3]
LEG_HIP_OFFSET_E = 45.0        # e: Hip offset to link plane (mm)
LEG_PIVOT_OFFSET_H = 35.0      # h: Vertical pivot offset (mm)
FOOT_BALL_OFFSET_M = 25.0      # m: Distance to squash ball center (mm)
FOOT_ANGLE_PHI = 15.0          # phi: Foot angular offset (deg)
FOOT_BALL_DIAMETER = 40.0      # Squash ball outer diameter (mm)

CAPSTAN_SMALL_DRUM_D_EFF = 14.5  # Small drum effective dia (mm)
CAPSTAN_LARGE_DRUM_D_EFF = 139.2 # Large drum effective dia (mm)
CAPSTAN_RATIO = 9.6            # Reduction ratio (139.2 / 14.5)
ROPE_DIAMETER = 1.0            # Dyneema DM20 cord dia (mm)

BODY_LENGTH = 380.0            # Hip-to-hip length (mm)
BODY_WIDTH = 180.0             # Hip-to-hip width (mm)
BODY_HEIGHT = 110.0            # Chassis core height (mm)
STANDING_HEIGHT_NOM = 300.0    # Z_nom: Nominal standing height (mm)

# Perception Mounts
CAM_MOUNT_X = 195.0            # Forward offset to camera lens (mm)
CAM_MOUNT_Y = 0.0              # Centered on body centerline (mm)
CAM_MOUNT_Z = 65.0             # Height above torso reference plane (mm)
CAM_PITCH_DEG = -15.0          # Downward pitch angle (deg)
CAM_FOV_DIAG_DEG = 120.0       # Diagonal FOV of Camera 3 Wide (deg)
TOF_MOUNT_X = 200.0            # Forward range sensor front bumper offset (mm)
TOF_MOUNT_Z = 30.0             # Range sensor height above ground (mm)
```

---

## 5. Downstream Repository Layout

```
/Users/tarushvkosgi/.t3/projects/dog1/
├── README.md
├── cad/                       # parameters.py, build_chassis.py, build_leg.py, build_capstan.py, export_all.py
├── stl/                       # Generated watertight STLs (chassis, legs_left, legs_right, transmission)
├── bom/                       # dog1_bom.csv: Sourcing BOM with Part, Qty, Supplier, Link, Prices
├── firmware/                  # platformio.ini, src/ (main.cpp, can_bus.cpp, kinematics.cpp, sensors.cpp, gait.cpp)
├── app/                       # package.json, src/ (joint overrides, gait picker, drive mode, live WebRTC camera view)
├── sim/                       # dog1_sim.py (PyBullet/MuJoCo), virtual_camera.py (synthetic image stream), dog1.urdf
└── docs/                      # spec.md, assembly.md, rope_routing.md, wiring.md, perception.md, calibration.md, safety.md
```

---

## 6. Zero-Hardware Acceptance Checks

1. **CAD Parametric Generation:** `python cad/export_all.py` compiles cleanly, outputting STEP/STL files to `stl/` in < 180s.
2. **STL Watertight & Volume:** Python mesh validator (`trimesh`) confirms every STL is watertight (`is_watertight == True`), has positive volume, and fits a 220x220x250 mm bed.
3. **BOM Budget Compliance:** Script parsing `bom/dog1_bom.csv` verifies total cost <= $2,200.00 (raised from $1,500.00 by the owner, 2026-11-18; decisions D34) and confirms valid supplier URLs.
4. **Firmware Compilation:** `pio run -d firmware/` compiles Teensy 4.1 codebase with 0 errors/warnings and flash usage < 60%.
5. **App Control & Video Loopback:** Headless app test validates socket connection, joint command dispatch, telemetry receipt, and synthetic camera stream display.
6. **Simulated Forward Locomotion:** `python sim/dog1_sim.py --steps 5000 --headless` trots forward >= 5.0m at >= 0.4 m/s with pitch/roll in +/- 10° and torso clearance > 150mm without falling.
7. **Kinematic Clearance & Clash Detection:** Mesh sweep across full workspace (Ab/Ad: +/- 30°, Joints A/B: +/- 60°) verifies zero collisions.
8. **Simulated Perception & Vision Feed:** `python sim/virtual_camera.py --test` renders a synthetic 720p 120° FOV image from camera pose and verifies app video pipeline consumes synthetic frames.
