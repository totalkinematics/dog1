"""dog1 master parameters: every CAD dimension lives here.

Units: millimetres and degrees. Values marked SPEC are copied verbatim from
docs/spec.md section 4.6. Every other value is a dog1 design choice; the
reasoning is in docs/decisions.md. Builders, the simulator model generator,
the clash check and the firmware constants generator all import this file.

Frames
------
Body frame: origin at the torso reference plane, at the body centre.
+X forward, +Y left, +Z up. The torso reference plane is the horizontal
mid-plane of the chassis core (BODY_HEIGHT / 2 above the chassis floor).
Hip pitch axes run along Y and sit LEG_PIVOT_OFFSET_H below that plane.
"""

from math import acos, atan2, cos, degrees, radians, sin, sqrt

# --------------------------------------------------------------------------
# Leg kinematics (SPEC)
# --------------------------------------------------------------------------
LEG_UPPER_LINK_C = 120.0       # SPEC c: crank (upper link) length, both cranks
LEG_LOWER_LINK_D = 180.0       # SPEC d: distal (lower link) length, both links
LEG_HIP_OFFSET_E = 45.0        # SPEC e: ab/ad axis to 5-bar link plane (lateral)
LEG_PIVOT_OFFSET_H = 35.0      # SPEC h: torso reference plane to hip pitch axis
FOOT_BALL_OFFSET_M = 25.0      # SPEC m: knee pin (distal junction) to ball centre
FOOT_ANGLE_PHI = 15.0          # SPEC phi: ball offset angle from rear distal link line
FOOT_BALL_DIAMETER = 40.0      # SPEC squash ball outer diameter

# Joint ranges, relative to the zero pose (SPEC 4.3)
ABAD_RANGE_DEG = 30.0          # +/- hip ab/ad
JOINT_A_RANGE_DEG = 60.0       # +/- front crank
JOINT_B_RANGE_DEG = 60.0       # +/- rear crank

# Coupled 5-bar limits (decisions D12), on top of the per-joint ranges. Crank
# angles are measured from straight down, + forward: front crank
# theta_A = +zero_half + q_A, rear crank theta_B = -zero_half + q_B.
JOINT_SPREAD_MIN_DEG = 20.0    # theta_A - theta_B: no crossing, no singular extension
JOINT_SPREAD_MAX_DEG = 140.0
LEG_DIRECTION_MAX_DEG = 45.0   # |(theta_A + theta_B) / 2|: foot stays below the hip

# Toward-centre limit (decisions D19): a front leg may point no further back,
# and a rear leg no further forward, than this mean crank angle. It keeps the
# legs clear of the battery cradle and of the other leg on the same side.
LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG = 20.0
# Gait foot neutral point: ahead of the front hips, behind the rear hips (D19).
GAIT_FOOT_NEUTRAL_OFFSET_X = 40.0
GAIT_STEP_HALF_MAX = 100.0     # +/- foot travel about the neutral point (0.4 m/s at 2 Hz)

# Control loop and links (decisions D22). Shared by the firmware, simulator and app.
CONTROL_RATE_HZ = 1000         # firmware control loop (IK, gait, safety)
CAN_BAUD = 1000000
CAN_COMMAND_RATE_HZ = 200      # Set_Input_Pos per driver; bus load budget in D22
ENCODER_FEEDBACK_RATE_HZ = 100 # encoder estimates requested by remote frame; ODrive 0.5.1 sends none unasked (D37)
IQ_POLL_RATE_HZ = 25           # Get_Iq requests per driver (foot contact backup)
COMMAND_TIMEOUT_MS = 300       # no command for this long: stop and hold stance
DRIVER_FEEDBACK_TIMEOUT_MS = 200   # missing heartbeat or encoder data: fault
DRIVER_RESTART_GAP_MS = 1000       # a heartbeat gap this long: the driver may have restarted, its turn is lost (D51); 0.5.1 sends none for 1.5 s after its start
DRIVER_WATCHDOG_S = 0.1        # each driver goes idle this long after the last frame addressed to it (D38)
DRIVER_HEARTBEAT_MS = 100      # heartbeat period set on each driver (D22)
DRIVER_VEL_LIMIT_TURN_S = 30.0 # driver velocity limit; the slew limit is 22.9 motor turns/s (D40)
DRIVER_UNDERVOLTAGE_V = 18.0   # 6 cells at 3.0 V (D40)
DRIVER_OVERVOLTAGE_V = 26.5    # a full pack is 25.2 V; protects the two bucks (D40)
DRIVER_REGEN_LIMIT_A = 10.0    # each driver's regenerated bus current into the pack; no brake resistor (D40)
JOINT_SPEED_MAX_RAD_S = 15.0   # joint target slew limit
ARM_SPEED_MAX_RAD_S = 1.0     # slew limit from arming until every leg reaches its first target (D44)
ARM_POSE_SCALE = 0.9           # arm only from poses inside the allowed set dilated by 1/0.9 (D44)
TILT_FAULT_DEG = 45.0          # 3D body tilt arccos(cos(roll)*cos(pitch)) past this for TILT_FAULT_MS: fault, drivers off (D45)
TILT_FAULT_MS = 200
FOLLOW_ERROR_MAX_RAD = 0.15    # a counted joint this far from its target for FOLLOW_ERROR_MS: fault (D45); a stalled joint saturates at 0.108, the sim trot's counted error peaks at 0.098
FOLLOW_ERROR_MS = 100          # in total within FOLLOW_ERROR_WINDOW_MS: a jam in a trot is past the limit 12-70% of the time (D45)
FOLLOW_ERROR_WINDOW_MS = 1000
FOLLOW_STALL_RAD_S = 1.0       # a joint faster than this counts only while moving away from its target: a healthy one lags a fast target (D45)
BATTERY_LOW_V = 20.4           # 6 cells at 3.4 V: telemetry warns (D45); the drivers stop at DRIVER_UNDERVOLTAGE_V
VBUS_POLL_RATE_HZ = 2          # Get_Vbus_Voltage requests to node 1; every driver is on the same bus (D45)

# Gait and command link (decisions D23).
GAIT_PERIOD_S = 0.5            # 2 Hz trot
GAIT_DUTY = 0.5                # stance fraction of the cycle
GAIT_STEP_HEIGHT = 40.0        # swing foot lift (mm)
GAIT_SPEED_MAX_MM_S = 600.0    # forward and lateral speed command limit
GAIT_YAW_RATE_MAX_RAD_S = 1.0
GAIT_SPEED_FILTER_S = 0.25     # first-order filter on the speed command
LINK_BAUD = 460800             # Pi 4 UART3 <-> Teensy Serial1 (spec 4.3, D2)
TELEMETRY_RATE_HZ = 50
STREAM_PORT = 8765             # Pi 4 and simulator WebSocket port (D25, D31)
APP_COMMAND_PERIOD_MS = 50     # app command rate, 6 per COMMAND_TIMEOUT_MS (D32)

# Sensing (decisions D24).
MOTOR_KV = 170.0               # MAD 5008 EEE V2.0, 170 KV (decisions D33)
MOTOR_POLE_PAIRS = 14          # MAD product page (D40)
MOTOR_KT_NM_PER_A = 8.27 / MOTOR_KV   # approximate torque constant; the firmware follows it
MOTOR_TESTED_TORQUE_NM = 1.09  # vendor test at MOTOR_TESTED_CURRENT_A (D33)
MOTOR_TESTED_CURRENT_A = 20.6
CAPSTAN_EFFICIENCY = 0.9       # rope drive efficiency used for current sizing (D33)


def joint_torque_current_a(joint_torque_nm, kt_nm_per_a):
    """Phase current for a joint torque through the capstan, linear (no saturation)."""
    return joint_torque_nm / (CAPSTAN_RATIO * CAPSTAN_EFFICIENCY * kt_nm_per_a)


IMU_RATE_HZ = 400              # spec 4.3, BNO086 game rotation vector
IMU_REPORT_INTERVAL_MS = max(1, 1000 // IMU_RATE_HZ)   # whole ms; the sensor caps at its own maximum
IMU_STALE_MS = 50
BALANCE_SHIFT_MAX = 30.0       # CoM shift clamp (mm)
BALANCE_FILTER_S = 0.3
TOF_PERIOD_MS = 40             # 25 Hz: >= TOF_TIMING_BUDGET_US + 4 ms guard (ST VL53L1X UM2510; spec 4.3 had 50 Hz)
TOF_TIMING_BUDGET_US = 33000   # >= 33 ms Long-mode min (valid in Short; shorter than 100 ms datasheet test budget)
TOF_ROI_SPADS = 8              # 8x8 of 16x16 SPADs (~1/4 collecting area, ~half the 27 deg FOV)
TOF_DISTANCE_MODE = "short"    # Short mode: datasheet 1.36 m dark / 1.35 m bright (Long 0.73 m bright) at 100 ms / 16x16 / 88% white
# Datasheet nominal max range by mode (mm, ST VL53L1X DS12385 Table 4, measured at 100 ms timing budget,
# full 16x16 SPAD ROI, and 88% white target — NOT guaranteed for dog1's 33 ms / 8x8 ROI on dark floors at
# 0.73-0.97 m slant; unmeasured until the bright-ambient / dark-floor bench check in docs/calibration.md §6).
# Used as an upper-bound sanity ceiling in firmware (CARBON-R5-1) and sim cap (OPUS-R4-9) until bench-measured.
TOF_MODE_RANGE_MAX_MM = {"short": 1350.0, "medium": 2900.0, "long": 3600.0}
TOF_RANGE_MAX_MM = TOF_MODE_RANGE_MAX_MM[TOF_DISTANCE_MODE]
# TOF_ROI_HALF_FOV_DEG is defined after TOF_FOV_DEG in the perception section.
TOF_STALE_MS = 200
OBSTACLE_GROUND_MARGIN = 100.0 # range this much shorter than the nearest ground return
OBSTACLE_RANGE_MAX = 1000.0    # never trigger beyond this range (mm)
OBSTACLE_CLEAR_MS = 500
FSR_ADC_BITS = 12
FSR_CONTACT_ON_COUNTS = 400.0
FSR_CONTACT_OFF_COUNTS = 200.0
IQ_CONTACT_ON_NM = 2.0         # |tau_A| + |tau_B| at the joints
IQ_CONTACT_OFF_NM = 1.0

# Zero pose: cranks symmetric about straight down, foot under the hip at
# LEG_ZERO_REACH (distance hip pitch axis -> knee pin).
LEG_ZERO_REACH = 245.0

# --------------------------------------------------------------------------
# Capstan transmission (SPEC)
# --------------------------------------------------------------------------
CAPSTAN_SMALL_DRUM_D_EFF = 14.5   # SPEC rope-centreline diameter, small drum
CAPSTAN_LARGE_DRUM_D_EFF = 139.2  # SPEC rope-centreline diameter, large drum
CAPSTAN_RATIO = CAPSTAN_LARGE_DRUM_D_EFF / CAPSTAN_SMALL_DRUM_D_EFF  # = 9.6
ROPE_DIAMETER = 1.0               # SPEC Dyneema DM20

ROPE_GROOVE_PITCH = 1.3           # helical groove pitch on the small drum
ROPE_HOLE_D = 1.4                 # small drum rope cross hole
SMALL_DRUM_WRAPS = 5              # rope turns on the small drum (capstan friction)
SMALL_DRUM_CORE_D = CAPSTAN_SMALL_DRUM_D_EFF - ROPE_DIAMETER   # groove root
SMALL_DRUM_FLANGE_D = CAPSTAN_SMALL_DRUM_D_EFF + 6.0
SMALL_DRUM_FLANGE_T = 2.0
SMALL_DRUM_HUB_D = 12.0           # set-screw hub
SMALL_DRUM_HUB_LEN = 4.0
SMALL_DRUM_BORE_D = 5.0           # motor shaft (5 mm on 50xx pancakes)
SMALL_DRUM_SET_SCREW = 3.0        # M3 grub screw onto the shaft flat (tapped M3 x 0.5 in 304 SS sleeve)
SMALL_DRUM_SET_SCREW_CLEAR_D = 3.2  # ISO 273 close M3 clearance through printed PET-CF outer hub wall (z = 0.4..3.6 mm; NEON-R7-1)

LARGE_DRUM_RIM_THICK = 9.0        # rim face width (rope runs in its groove)
LARGE_DRUM_WEB_THICK = 5.0        # spoke web thickness
LARGE_DRUM_ANCHOR_LAND_DEG = 15.0 # rope anchor land at each sector end (decisions D13)
LARGE_DRUM_HUB_D = 56.0           # full-circle hub; carries the crank bolt circle
LARGE_DRUM_GROOVE_DEPTH = 0.6     # half-round groove for the rope centreline
LARGE_DRUM_RIM_BAND = 8.0         # radial depth of the rim
# Crank arm direction in the large drum sketch frame (sector centred at -90 deg).
# The 3 crank bolts sit at +60, +180, +300 deg from it (decisions D7).
CRANK_DRUM_CLOCK_DEG = -90.0

LARGE_DRUM_RIM_R = CAPSTAN_LARGE_DRUM_D_EFF / 2 - ROPE_DIAMETER / 2 + LARGE_DRUM_GROOVE_DEPTH
CAPSTAN_RUNNING_GAP = 1.0         # small drum flange to large drum rim
# The centre distance clears the small drum flanges past the large drum rim.
# The ratio depends only on the two rope diameters (decisions D10).
CAPSTAN_CENTRE_DIST = LARGE_DRUM_RIM_R + SMALL_DRUM_FLANGE_D / 2 + CAPSTAN_RUNNING_GAP

# Rope tangent geometry (decisions D13): each strand leaves the large drum where
# the common external tangent of the two rope circles touches it, at +/- this
# angle from the line to the small drum centre.
CAPSTAN_TANGENT_DEG = degrees(
    acos((CAPSTAN_LARGE_DRUM_D_EFF - CAPSTAN_SMALL_DRUM_D_EFF) / 2 / CAPSTAN_CENTRE_DIST)
)


def large_drum_sector_deg(rom_deg):
    """Rim sector that keeps the rope on the rim from anchor to tangent point over the ROM."""
    return rom_deg + 2 * CAPSTAN_TANGENT_DEG + 2 * LARGE_DRUM_ANCHOR_LAND_DEG


PITCH_DRUM_SECTOR_DEG = large_drum_sector_deg(2 * max(JOINT_A_RANGE_DEG, JOINT_B_RANGE_DEG))
ABAD_DRUM_FIXED_LAND_DEG = 5.0    # fixed-end anchor land past -30 deg ab/ad tangent (1.60 deg cylindrical groove past 3.40 deg cap; clears Pitch Motors A/B so all 4 carriers retain 6/6 intact hex-socket walls, NEON-R5-2)
ABAD_DRUM_SECTOR_DEG = 2 * ABAD_RANGE_DEG + 2 * CAPSTAN_TANGENT_DEG + LARGE_DRUM_ANCHOR_LAND_DEG + ABAD_DRUM_FIXED_LAND_DEG

# Jackscrew tensioner (SPEC: integrated M3 jackscrews on the large drums; D13; review
# 2026-12-01, D1M-2). Both ends of a large drum are the same: the rope runs round the
# rounded end of the rim in its groove, back inside the rim, and two turns round the
# screw between two washers under its head, clamped by a nut. The screw slides
# through the end block; a nylon-insert nut on the block's far face draws it through.
# One end is fixed, its screw drawn fully in; the other tensions. Two 5.5 mm spanners
# from the drum faces do all of it. Positions: build_capstan.tensioner_layout().
TENSIONER_SCREW = 3.0
TENSIONER_TRAVEL = 8.0
TENSIONER_BLOCK_W = LARGE_DRUM_RIM_THICK   # flush with both drum faces
TENSIONER_BLOCK_L = 7.0                    # along the screw; the nylon-insert nut bears on it
TENSIONER_HEAD_H = 2.0                     # ISO 4017 M3 hex head (5.5 AF, as the nuts)
# DIN 125 M3 washer. The 9 mm DIN 9021 fitted for dog1-hardware-1 F3 answered a rope line that ended inside the
# washer; on the rope's real path over the washer's rim (build_capstan.rope_into_clamp) the 7 mm one clears the hex
# head by 0.37 mm and stands 1 mm in from both drum faces, where the 9 mm one was flush (Neon re-check 2026-12-02,
# dog1-hardware-3 R3-1)
TENSIONER_WASHER_D = 7.0
TENSIONER_WASHER_T = 0.5
TENSIONER_NYLOCK_H = 4.0                   # DIN 985 M3 nylon-insert nut
TENSIONER_THREAD_OUT = 1.0                 # thread past the nylon-insert nut at full slack
TENSIONER_SPANNER_JAW = 3.0                # 5.5 mm open spanner jaw beside a nut flat
TENSIONER_CLEAR = 0.5                      # screw hardware to the rim's inner face
TENSIONER_ANTIROT_CLEAR = 0.10             # sliding clearance per side from M3 hex flat to 5.70 mm AF monolithic hex socket
LARGE_DRUM_WEB_MIN = 2.4                   # PETG left between a tensioner pocket and a lightening hole (D49)
ROPE_CORNER_BOUND = 0.6
"""mm the rope's surface may overlap the rim's inner corner off the cap, measured toward the drum's axis, while D55
holds it: 0.195 mm at worst after lowering the jackscrew axis for 5.5 mm spanner clearance (0.505 mm before,
rope_corner_overlap_mm; Neon re-check 2026-12-02, dog1-hardware-5 R5-2). A change that pushes it further fails
test_the_rope_overlaps_the_rim_corner_by_a_bounded_amount."""
TENSIONER_SCREW_LENGTHS = (16, 20, 25, 30, 35, 40)   # stocked M3 hex head lengths
# The rope's two turns round the screw may lie on each other: a DIN 125 washer left a 1.9 mm ledge
# round the 3.2 mm bore, under two rope diameters, and the clamped rope flattens wider (Neon review C33).
TENSIONER_ROPE_LAYERS = 2


def tensioner_thin_stack_shift():
    """How much further the screw is drawn in when the rope turns lie side by side and flatten to 0.7 of their
    diameter, against the stacked turns the layout counts: the tail's pocket takes it (Neon re-check 2026-12-02,
    dog1-hardware-3 R3-1)."""
    return (TENSIONER_ROPE_LAYERS - 0.7) * ROPE_DIAMETER


def tensioner_stack_mm():
    """Screw needed under the head at full slack: washer, rope (both turns, stacked), washer, clamp nut,
    travel, block, washer, nylon-insert nut, thread out (M3_NUT_THICK is defined below)."""
    return (3 * TENSIONER_WASHER_T + TENSIONER_ROPE_LAYERS * ROPE_DIAMETER + M3_NUT_THICK + TENSIONER_TRAVEL
            + TENSIONER_BLOCK_L + TENSIONER_NYLOCK_H + TENSIONER_THREAD_OUT)


def tensioner_screw_length():
    """The jackscrew: the shortest stocked M3 hex head screw that takes the stack."""
    return min(n for n in TENSIONER_SCREW_LENGTHS if n >= tensioner_stack_mm())


# --------------------------------------------------------------------------
# Body (SPEC)
# --------------------------------------------------------------------------
BODY_LENGTH = 380.0            # SPEC hip-to-hip length
BODY_WIDTH = 180.0             # SPEC hip-to-hip width
BODY_HEIGHT = 110.0            # SPEC chassis core height
STANDING_HEIGHT_NOM = 300.0    # SPEC Z_nom: ground -> torso reference plane

CHASSIS_WALL = 4.0
CHASSIS_FLOOR = 4.0
CHASSIS_CORE_LENGTH = BODY_LENGTH - 60.0   # printed core between hip blocks
CHASSIS_CORE_WIDTH = BODY_WIDTH - 2 * 40.0  # ab/ad drums sit outboard
CHASSIS_SPLIT_FLANGE = 10.0                # bolted splice at x = 0
CHASSIS_SPLICE_BOLTS = 6                   # M4 through-bolts across the splice

EBOX_LENGTH = 200.0
EBOX_WIDTH = CHASSIS_CORE_WIDTH
EBOX_HEIGHT = 45.0
EBOX_WALL = 2.4

# --------------------------------------------------------------------------
# Perception mounts (SPEC values, body frame)
# --------------------------------------------------------------------------
CAM_MOUNT_X = 195.0            # SPEC forward offset to camera lens
CAM_MOUNT_Y = 0.0              # SPEC
CAM_MOUNT_Z = 65.0             # SPEC above torso reference plane
CAM_PITCH_DEG = -15.0          # SPEC downward pitch
CAM_FOV_DIAG_DEG = 120.0       # SPEC Camera Module 3 Wide diagonal FOV
CAM_IMAGE_W = 1280
CAM_IMAGE_H = 720
CAM_BOARD_W = 25.0             # Camera Module 3 PCB 25 x 24 mm
CAM_BOARD_H = 24.0
CAM_HOLE_SPACING_X = 21.0      # M2 holes, 21 x 12.5 mm pattern
CAM_HOLE_SPACING_Y = 12.5
CAM_HOLE_D = 2.2
CAM_LENS_CLEAR_D = 12.0

TOF_MOUNT_X = 200.0            # SPEC forward offset (front bumper)
TOF_MOUNT_Y = 0.0
TOF_MOUNT_Z = 30.0             # SPEC; read as above torso reference plane (decisions D4)
TOF_PITCH_DEG = -20.0          # look down-forward at shin-height obstacles
TOF_FOV_DEG = 27.0             # VL53L1X
TOF_ROI_HALF_FOV_DEG = TOF_FOV_DEG / 2 * TOF_ROI_SPADS / 16   # 8x8 ROI half angle (D24)
TOF_BOARD_W = 25.4             # SparkFun Qwiic VL53L1X 1.0 x 1.0 in
TOF_BOARD_H = 25.4
TOF_HOLE_SPACING = 20.3        # 0.8 in square hole pattern
TOF_HOLE_D = 3.3

IMU_BOARD_W = 25.4             # SparkFun BNO086 Qwiic 1.0 x 1.0 in
IMU_BOARD_H = 25.4
IMU_HOLE_SPACING = 20.3
IMU_HOLE_D = 3.3
IMU_SPLICE_GAP = 5.0           # board edge to the chassis splice wall
IMU_STANDOFF_H = 6.0           # M3 insert standoffs on the front core half floor
IMU_STANDOFF_D = 7.0
# Just forward of the x = 0 splice wall (decisions D8).
IMU_MOUNT_X = CHASSIS_SPLIT_FLANGE / 2 + IMU_SPLICE_GAP + IMU_BOARD_W / 2
IMU_MOUNT_Y = 0.0
IMU_MOUNT_Z = -BODY_HEIGHT / 2 + CHASSIS_FLOOR + IMU_STANDOFF_H   # board underside

# --------------------------------------------------------------------------
# Companion computer: Raspberry Pi 4 Model B (owner change, decisions D2)
# Lies flat in the top e-box, long axis along X, ports facing aft.
# --------------------------------------------------------------------------
PI4_BOARD_L = 85.0             # board length (along X)
PI4_BOARD_W = 56.0             # board width (along Y)
PI4_BOARD_THICK = 1.6
PI4_HOLE_SPACING_X = 58.0      # M2.5 hole pattern 58 x 49 mm
PI4_HOLE_SPACING_Y = 49.0
PI4_HOLE_EDGE_INSET = 3.5      # hole centres in from the board edges (hole end)
PI4_HOLE_D = 2.7               # M2.5 clearance
PI4_INSERT_D = 3.6             # M2.5 heat-set insert pilot
PI4_INSERT_DEPTH = 4.0
PI4_STANDOFF_H = 8.0           # air gap under the board
PI4_STANDOFF_D = 6.5
PI4_COMPONENT_H = 16.0         # tallest part above the PCB (USB / Ethernet stack)
PI4_PORT_CUTOUT_H = 18.0       # aft wall opening for USB-A / Ethernet
PI4_SOC_FROM_HOLE_END = 29.0   # SoC centre from the hole-end edge (approx., fan placement)
PI4_SOC_FROM_SIDE = 32.0       # SoC centre from the GPIO-header edge (approx.)
PI4_HEATSINK_H = 10.0

# Owned board (owner, 2026-11-18): 2019 Raspberry Pi 4 Model B (rev 1.1),
# 4 GB RAM, Wi-Fi + Bluetooth, 64 GB microSD. The streamer keeps the
# conservative 2 GB-class budget below, so the 4 GB board has ample headroom.
PI4_RAM_GB = 4
PI4_STORAGE_GB = 64
PI4_BOARD_REV = "1.1"             # 2019 boards: USB-C rejects e-marked cables
PI4_STREAMER_RSS_LIMIT_MB = 512    # streamer peak RSS budget

# Power (decisions D2): its own 24 V -> 5.1 V buck, >= 3 A continuous, into USB-C.
PI4_POWER_CAMERA_LOAD_W = 6.0      # Pi 4 + Camera Module 3, 720p30 hardware H.264
PI4_SUPPLY_V = 5.1
PI4_SUPPLY_MIN_CONT_A = 3.0

# BOM (decisions D2): owned board, listed at 0.00; the budget check also
# totals the BOM with the board at its 2 GB replacement price.
PI4_BOM_UNIT_PRICE = 0.00
PI4_BOM_NOTE = "owned"

# Placement in the top e-box (e-box frame: origin at the e-box floor centre,
# +X forward). Ports face aft, so the aft board edge sits at the aft wall.
PI4_EDGE_GAP = 1.0                 # board edge to inner aft wall
PI4_MOUNT_X = -(EBOX_LENGTH / 2 - EBOX_WALL - PI4_EDGE_GAP - PI4_BOARD_L / 2)
PI4_MOUNT_Y = 0.0

FAN_SIZE = 30.0                # 30 mm 5 V fan in the e-box lid, exhausting up
FAN_THICK = 10.0
FAN_HOLE_SPACING = 24.0
FAN_HOLE_D = 3.4
VENT_SLOT_W = 3.0              # intake (floor, side walls) and outlet (aft) slots
VENT_SLOT_L = 24.0
VENT_SLOT_PITCH = 6.0
VENT_SLOT_COUNT = 6

# Top e-box details (Pi 4 at the aft end, Teensy and harness at the fore end).
EBOX_FLOOR = 3.0
EBOX_LID_THICK = 3.0
EBOX_CORNER_POST = 8.0         # square corner posts carry the lid's M3 inserts
EBOX_POST_SCREW_RELIEF = 4.0   # coaxial M3 clearance bore below the insert so M3x25 cradle bolts cannot bottom out
EBOX_MOUNT_X = 80.0            # 4x M3 floor holes into the chassis core top
EBOX_MOUNT_Y = 38.0
EBOX_HARNESS_SLOT_X = 50.0     # floor pass-through to the chassis core
EBOX_HARNESS_SLOT_L = 40.0
EBOX_HARNESS_SLOT_W = 14.0
EBOX_SIDE_VENT_Z0 = 4.0        # side and aft vent slot bottom above the floor top
EBOX_AFT_VENTS_PER_SIDE = 2    # outlet slots each side of the port cutout
PI4_PORT_CUTOUT_W = 54.0       # aft wall opening for the USB-A / Ethernet stack
PI4_USBC_FROM_HOLE_END = 11.2  # USB-C centre from the hole-end board edge (+Y edge when ports face aft)
PI4_USBC_CUTOUT_W = 14.0       # side wall opening the USB-C plug passes through
PI4_USBC_CUTOUT_H = 9.0
PI4_USBC_ABOVE_PCB = 1.6       # USB-C receptacle centre above the PCB top
CSI_SLOT_W = 18.0              # fore wall slot for the 15-pin camera ribbon
CSI_SLOT_H = 3.0
CSI_SLOT_Z = 6.0               # slot centre above the floor top
FAN_OPENING_D = FAN_SIZE - 2.0
FAN_GRILLE_BARS = 3
FAN_GRILLE_BAR_W = 2.0

# --------------------------------------------------------------------------
# Chassis core details and perception brackets (decisions D8)
# --------------------------------------------------------------------------
CHASSIS_END_WALL = 8.0            # end walls carry the hip block bolts and ToF inserts
CHASSIS_LIP_W = 12.0              # inward lips along the top of both side walls
CHASSIS_LIP_THICK = 8.0
CHASSIS_SPLICE_BOLT_Y = 40.0      # 6x M4 through the splice walls
CHASSIS_SPLICE_BOLT_Z = (-40.0, 0.0, 40.0)
CHASSIS_SPLICE_OPENING_W = 60.0   # harness pass-through in both splice walls
CHASSIS_SPLICE_OPENING_H = 60.0
HIP_BLOCK_BOLT_Y = 38.0           # 4x M4 through each end wall into its hip block
HIP_BLOCK_BOLT_Z = 40.0
# Cable pass-through cutouts in the chassis core and ToF flange (Audit 2026-12-07, DOG1-CAD-BOM-DOCS-8).
TOF_CABLE_SLOT_W = 12.0           # along Y, inside the hip block's ToF notch and clear of ToF M3 bolts
TOF_CABLE_SLOT_H = 8.0            # along Z, below the ToF bracket arm
TOF_CABLE_SLOT_Z = 17.5           # z in [13.5, 21.5]
CHASSIS_HARNESS_HOLE_X = 130.0    # centre X of the leg harness pass-through in each core side wall
CHASSIS_HARNESS_HOLE_Z = 31.0     # centre Z, below the top lip (z = 47)
CHASSIS_HARNESS_HOLE_W = 14.0     # span along Z (45 deg self-supporting roof in +X for x-up printing)
CHASSIS_HARNESS_HOLE_H = 10.0     # straight section along X (x in [125, 135], roof peak at x = 142)

# Hip layout (decisions D9): the ab/ad axis runs along X at the spec hip-to-hip
# half-width; the 5-bar plane sits e outboard of it; the pitch drums sit between.
ABAD_AXIS_Y = BODY_WIDTH / 2
ABAD_AXIS_Z = -LEG_PIVOT_OFFSET_H
LINK_PLANE_Y = ABAD_AXIS_Y + LEG_HIP_OFFSET_E
# Radius around the ab/ad axis that holds the ab/ad bearing bosses and the
# carrier hub. The pitch drums start beyond it, so nothing inside it can meet a
# pitch drum at any ab/ad or pitch angle (decisions D10).
ABAD_ENVELOPE_R = 16.0
PITCH_DRUM_MIN_Y = ABAD_AXIS_Y + ABAD_ENVELOPE_R + 2.0   # inner pitch drum may not start inboard of this
# PITCH_DRUM_INNER_Y is derived from the pitch stack at the end of this file (D11).
HIP_SWEEP_CLEARANCE_MIN = 10.0            # pitch drum sweep to core side wall
HIP_SWEEP_MARGIN = 2.0                    # added to the drum radius in the hip block sweep check

# Hip block (decisions D10): one per end, bolted to the core end wall. It
# carries both ab/ad bearing bosses and both ab/ad motors at that end.
HIP_BLOCK_PLATE_T = 8.0
HIP_BLOCK_PLATE_HALF_W = 58.0
HIP_BLOCK_PLATE_Z0 = -BODY_HEIGHT / 2
HIP_BLOCK_PLATE_Z1 = 50.0
HIP_BLOCK_TOF_NOTCH_CLEAR = 1.0           # notch around the ToF bracket flange
ABAD_BOSS_R = ABAD_ENVELOPE_R - 1.0
ABAD_BOSS_L = 16.0                        # forward boss projection past end wall (keeps CARRIER_X0 = 176.5 mm)
ABAD_BOSS_AFT_EXT = 46.0                  # aft boss extension along core sides (x = 114..176 -> 57 mm 6801 span, OPUS-R4-4)
HIP_ARM_H = 24.0                          # web from the end plate to each boss
HIP_SADDLE_T = 8.0                        # under-core cross-tie saddle thickness (z = -63..-55; 12 mm floor grip -> M4 x 20)
HIP_SADDLE_BOLT_X = (121.0, 140.0)        # 4x floor and 4x side-wall M4 x 20 saddle bolts into core_half
HIP_SADDLE_SIDE_BOLT_Z = -12.0            # side-wall M4 x 20 bolt Z (9 mm above arm top, 36 mm below harness cutout)
HIP_SADDLE_SIDE_Z1 = -3.0                 # top Z of side-wall cheek bolt flange (9 mm margin above side bolts)
ABAD_PLATE_RING_T = 3.5                   # drum-side outer motor-plate stiffening ring (clears drum, washers, ropes & rim)
ABAD_MOTOR_PLATE_T = 4.0
ABAD_MOTOR_PLATE_D = 44.0
ABAD_DRUM_GAP = 1.0                       # motor plate to small drum hub; boss end to ab/ad drum

CAM_BRACKET_X0 = 110.0            # aft end of the bracket base on the core top lips
CAM_BRACKET_BOLT_X = (120.0, 150.0)
CAM_BRACKET_BOLT_Y = 38.0
CAM_BRACKET_BASE_T = 4.0
CAM_BRACKET_NECK_W = 36.0
CAM_PLATE_SIZE = 32.0
CAM_PLATE_T = 3.0
CAM_STANDOFF_H = 3.0              # M2 standoffs; board on the plate's front face
CAM_BOARD_THICK = 1.0
CAM_LENS_DEPTH = 10.0             # PCB front face to lens front (approx.; measure the camera)
CAM_LENS_OFFSET_Z = 0.0           # lens centre above the hole-pattern centre (approx.; measure)
CAM_PLATE_SETBACK = CAM_STANDOFF_H + CAM_BOARD_THICK + CAM_LENS_DEPTH

TOF_BRACKET_FLANGE_W = 40.0
TOF_BRACKET_FLANGE_H = 40.0
TOF_BRACKET_FLANGE_T = 4.0
TOF_BRACKET_BOLT_Y = 12.0         # 2x M3 into end wall inserts at z = TOF_MOUNT_Z
TOF_BRACKET_ARM_W = 12.0
TOF_BRACKET_ARM_H = 8.0
TOF_PLATE_SIZE = 30.0
TOF_PLATE_T = 3.0
TOF_STANDOFF_H = 3.0              # board on the plate's front face
TOF_BOARD_THICK = 1.6
TOF_SENSOR_H = 1.0
TOF_PLATE_SETBACK = TOF_STANDOFF_H + TOF_BOARD_THICK + TOF_SENSOR_H

# --------------------------------------------------------------------------
# Actuator envelope (checked against the BOM motor, decisions D6)
# --------------------------------------------------------------------------
MOTOR_DIA = 56.0               # MAD 5008 EEE V2.0 (D33)
MOTOR_HEIGHT = 30.7            # mount face to bell stub end, modelled at full diameter (conservative, D33)
MOTOR_BOLT_CIRCLE = 25.0       # 4x M3 on the stator mount face
MOTOR_BOLT_COUNT = 4
MOTOR_SHAFT_D = 5.0
MOTOR_SHAFT_LEN = 12.0
MOTOR_SHAFT_FLAT_DEPTH = 0.65  # conservative unmeasured D-flat depth on 5 mm shaft (measure on D33/D35 samples; 0.50 mm flat has ~6% more modulus; I1)
MOTOR_BEARING_SPACING_MM = 12.0  # nominal 5008 internal bearing spacing estimate (8..14 mm range; measure on D33/D35 samples; M3)
MOTOR_SHAFT_SY_MIN_MPA = 850.0   # minimum verified yield for D36 path (a): 4140 HT (>=34 HRC, Sy >= 850 MPa) / 17-4PH H900 (>=1000 MPa) / 52100 H&G (>=1200 MPa); drops 800 MPa grades that dip to SF 1.248 < 1.25 at E_petcf = 5000 MPa; NEVER annealed drill rod (M5 / OPUS-R10-2)
SHAFT_STATIC_SF = 1.25           # uniform static yield safety factor for Drum A & Drum B shafts at E_petcf = 3500 & 5000 MPa (OPUS-R10-2)
MOTOR_SHAFT_HARDENED_SY_MPA = 1200.0  # conservative yield floor for 5 mm h6 hardened & ground 52100/GCr15 linear shaft (58-62 HRC; M1/M5)
MOTOR_SHAFT_HARDENED_SE_MPA = 540.0   # Marin endurance limit Se for ground 5 mm 52100/GCr15 linear shaft (Se'=700 cap * ka * kb * ke(90%); M2)
MOTOR_PILOT_D = 12.0           # clearance for the stator boss
ENCODER_MAGNET_D = 8.0         # SPEC diametric magnet on rotor rear
ENCODER_MAGNET_H = 2.5         # 8 x 2.5 mm magnet on the bell stub, beyond MOTOR_HEIGHT (D33)

# --------------------------------------------------------------------------
# Bearings (standard sizes, see BOM)
# --------------------------------------------------------------------------
BEARING_693 = (3.0, 8.0, 4.0)       # idlers, small drum outboard support
BEARING_693_C0_N = 150.0            # 693ZZ static radial load rating C0 (generic/SKF ~150 N; NSK 180 N; OPUS-R5-2)
BEARING_685_C0_N = 281.0            # NSK 685ZZ (5x11x5) motor internal bearing static radial rating C0r (M3)
BEARING_695_C0_N = 430.0            # NSK 695ZZ (5x13x4) motor internal bearing static radial rating C0r (M3)
BEARING_MR106 = (6.0, 10.0, 3.0)    # link pins
MR106_INNER_LAND_D = 7.0             # inner ring shoulder (Chenghui MR106ZZ sheet): a spacer wider than this rubs the shield
KNEE_SPACER_OD = 7.0                 # K&S 9825 brass tube, 0.45 mm wall (Neon review M27, D58)
KNEE_SPACER_ID = 6.1
BEARING_6801 = (12.0, 21.0, 5.0)    # ab/ad axle
BEARING_6801_INNER_LAND_D = 13.8    # SKF 61801-2RS1 max shaft abutment da_max = 13.8 mm (da_min = 13.6 mm; seal lip land d2 ~ 14.1 mm, Da_max = 19.0 mm; m5)
BEARING_6801_C0_GENERIC_N = 670.0   # unbranded/FBJ 6801-2RS static rating C0 (fails D50 landing; M4)
BEARING_6801_C0_BRANDED_N = 915.0   # branded SKF 61801-2RS1 static rating C0 (M4 / OPUS-R5-3 / CARBON-R6-1)
BEARING_6801_C0_NSK_N = 1040.0      # branded NSK 6801DDU / NTN 6801LLU static rating C0 (CARBON-R6-1 / OPUS-R6-1)
BEARING_6801_C0_LLU_MAX_N = 1272.0  # Enduro 6801 LLU MAX full-complement 12x21x5 C0 (still 114.9% overloaded at governing 1,461.2 N; OPUS-R7-1)
BEARING_6704 = (20.0, 27.0, 4.0)    # hip pitch coaxial drums
BEARING_6705 = (25.0, 32.0, 4.0)    # hip pitch shaft in leg core

LINK_PIN_D = BEARING_MR106[0]
HIP_SHAFT_D = BEARING_6704[0]
ABAD_SHAFT_D = BEARING_6801[0]
ABAD_SHAFT_SY_MIN_MPA = 650.0  # minimum yield for 12 mm ab/ad shafts: pre-hardened 4140 HT (28-32 HRC, Sy >= 655 MPa) or hardened 52100/SUJ2/CF53 (Sy >= 700-1200 MPa) -> SF >= 2.0 at 316.1 MPa (NEON-R6-1)

# --------------------------------------------------------------------------
# Links
# --------------------------------------------------------------------------
LINK_WIDTH = 16.0              # in the 5-bar plane, perpendicular to the link
LINK_THICK = 8.0               # along the pitch axis
LINK_BOSS_D = BEARING_MR106[1] + 6.0
LINK_PLANE_GAP = 1.0           # axial gap between stacked links
LINK_PIN_PRESS_D = LINK_PIN_D - 0.1   # 6 mm pin pressed into a link end
CRANK_HUB_D = LARGE_DRUM_HUB_D  # crank hub, bolts face to face onto the drum hub
CRANK_BOLT_CIRCLE_D = 46.0     # 3x M3 into the large drum web
CRANK_BOLT_COUNT = 3
CRANK_BORE_D = 25.5            # clears stationary 6704-2RS inner ring, seal (~25 mm) and 22 mm pitch-shaft spacers
CRANK_CBORE_D = 6.0            # counterbore for ISO 4762 M3 socket head (5.5 mm OD)
CRANK_CBORE_DEPTH = 3.5        # recesses 3.0 mm head 0.5 mm below outboard face so Crank A clears Drum B's hub

# Foot (decisions D7): the squash ball sits outboard of the rear distal link,
# clamped against a TPU cup on a spigot; the FSR sits in the cup under the ball.
FOOT_MOUNT_BOSS_D = 32.0       # foot boss and outboard spigot diameter
FOOT_SPIGOT_LEN = 6.0
FOOT_BALL_BOLT = 3.0           # 2x M3 through the ball shell, washers inside
FOOT_BOLT_RADIUS = 12.0        # bolts at +/- this from the boss centre
FOOT_CUP_OD = FOOT_MOUNT_BOSS_D
FOOT_CUP_THICK = 4.0
FSR_PAD_D = 18.3               # Interlink FSR402 overall pad diameter (12.7 active)
FSR_POCKET_DEPTH = 0.8
FSR_TAIL_SLOT_W = 8.0          # tail exit slot in the cup face
FSR_WIRE_GROOVE_W = 3.0        # wire groove on the inboard face of the rear distal link
FSR_WIRE_GROOVE_DEPTH = 1.5
FSR_WIRE_GROOVE_Y = -5.5       # groove offset from the link centreline (foot side)

# --------------------------------------------------------------------------
# Fasteners and print
# --------------------------------------------------------------------------
M2_CLEAR = 2.4
M3_CLEAR = 3.4
M3_HEAD_D = 5.5                # ISO 4762 socket head diameter
M3_HEAD_H = 3.0                # ISO 4762 socket head height
M4_CLEAR = 4.5
M4_HEAD_D = 7.0                # ISO 4762 M4 socket head diameter
M4_HEAD_H = 4.0                # ISO 4762 M4 socket head height
M3_TAP_D = 2.5                 # M3 tapped (self-threading) hole
M3_INSERT_D = 4.0              # heat-set insert pilot hole
M3_INSERT_DEPTH = 5.7
M3_NUT_AF = 5.5
M3_NUT_THICK = 2.4
M4_NUT_AF = 7.0
M4_WASHER_D = 9.0              # DIN 125 M4 flat washer outer diameter
M4_WASHER_ID = 4.3             # DIN 125 M4 flat washer inner diameter (polymer contact ID = max(4.3, M4_CLEAR=4.5) -> A = 47.71 mm^2; NEON-R9-4)
M4_WASHER_T = 0.8              # DIN 125 M4 flat washer thickness
M4_NYLOCK_H = 5.0              # DIN 985 M4 nylon-insert locknut height
M4_NUT_FACTOR_K = 0.20         # dry stainless/steel nut factor K in T_seat = K * d * F (OPUS-R8-1)
M4_SEAT_TORQUE_MIN_NM = 0.50   # seating torque ABOVE each DIN 985 nut's measured running prevailing torque T_p (625 N preload)
M4_SEAT_TORQUE_MAX_NM = 0.70   # seating torque ABOVE T_p (875 N preload -> 18.34 MPa <= 20 MPa PETG creep on 4.5 mm hole; OPUS-R8-1 / NEON-R9-4)
PETG_WASHER_CREEP_LIMIT_MPA = 20.0  # conservative PETG bearing creep limit under DIN 125 M4 flat washer
PETG_INTERLAYER_TENSION_ALLOW_MPA = 10.0  # conservative printed PETG Z-axis interlayer tension allowable: 20 MPa conservative printed Z-axis strength / SF 2.0 static landing factor (OPUS-R10-1)
PETG_INTERLAYER_HOT_VOL_MAX_CM3 = 0.25    # max total away-element volume exceeding PETG_INTERLAYER_TENSION_ALLOW_MPA (prevents sub-0.5% localized hot zones from hiding below element-max-GP p99.5; OPUS-R11-3)
PRESS_FIT = 0.05               # bearing seat undersize (radial, per side)
CLEARANCE = 0.3                # sliding fit
FILLET = 1.0
STL_LINEAR_TOL = 0.05          # STL chordal deviation (mm)
STL_ANGULAR_TOL = 0.2          # STL angular deviation (rad)

PRINT_BED_X = 220.0
PRINT_BED_Y = 220.0
PRINT_BED_Z = 250.0

# --------------------------------------------------------------------------
# Mass estimate inputs for the simulator (kg)
# --------------------------------------------------------------------------
# Bottom-up CAD + hardware mass basis at 75% effective print fill (1.27 g/cm^3 PETG,
# 1.24 g/cm^3 PLA+) and 100% PET-CF (1.30 g/cm^3), synced to stl/manifest.csv (D59):
#   4x corner (1.155 kg) + 2x hip (0.800 kg) + battery (0.940 kg) + ebox (0.506 kg)
#   + core/cradle/ebox plastic & misc hardware (1.274 kg) = 8.94 kg total.
# MASS_TOTAL_TARGET is stated on the D33 baseline-motor convention so sim/model.py:masses()
# evaluates total = MASS_TOTAL_TARGET + (MASS_SBC_PACKAGE - MASS_PI_ZERO_PACKAGE)
#                   - 12 * (MASS_MOTOR_BASELINE - MASS_MOTOR) = 8.94 kg.
MASS_TOTAL_TARGET = 9.71          # yields 8.94 kg bottom-up total with D33 130 g motors (D59)
MASS_MOTOR = 0.13                 # MAD 5008 EEE V2.0, 130 g (D33)
MASS_MOTOR_BASELINE = 0.20        # motor mass assumed in MASS_TOTAL_TARGET (D33)
MASS_XDRIVE = 0.03
MASS_BATTERY = 0.82
# Pi 4 46 g + heatsink 8 g + fan 7 g + 5 V buck 12 g + USB-C lead 13 g = 86 g,
# +70 g over the spec's Pi Zero 2 W (16 g). decisions D2.
MASS_SBC_PACKAGE = 0.086
MASS_PI_ZERO_PACKAGE = 0.016      # the spec's SBC that the Pi 4 replaced (D2)
MASS_HIP_BLOCK = 0.54             # 470.1 cm^3 PETG @ 75% (448 g) + 4x 6801 + 2x 693 + 2x small drum A + 12x M4 bolts (D59)
MASS_EBOX_ELECTRONICS = 0.42      # 12 XDrives, Teensy, bucks, CAN board, wiring
MASS_CARRIER_STRUCTURE = 0.71     # 308.5 cm^3 carrier (294 g) + 2 pitch drums (114 g) + small drums/sleeves (25 g) + 102/112 mm ab/ad & 80 mm pitch shafts/collar/bearings (279 g) (D59)
MASS_LEG_LINK = 0.035             # each crank and distal link
MASS_FOOT = 0.045                 # squash ball, TPU cup, bolts

# Simulator (decisions D27).
# 9.4 Nm at the joint: the motor's tested 1.09 Nm at 20.6 A through the capstan. Spec 2 and 3 say 12 Nm, which
# needs 26-29 A, past the motor's listed maximum (D39).
JOINT_TORQUE_MAX = MOTOR_TESTED_TORQUE_NM * CAPSTAN_RATIO * CAPSTAN_EFFICIENCY
DRIVER_CURRENT_LIM_A = MOTOR_TESTED_CURRENT_A   # XDrive current_lim; commissioning starts at half (D39)
SIM_TIMESTEP = 0.001              # matches CONTROL_RATE_HZ
SIM_JOINT_KP = 80.0               # position actuator stiffness (Nm/rad at the joint)
SIM_JOINT_KV = 1.0                # position actuator damping (Nm s/rad)
SIM_JOINT_ARMATURE = 0.003        # reflected rotor inertia, about 3e-5 kg m2 x 9.6^2
SIM_FOOT_FRICTION = 1.0           # squash ball on a hard floor


# --------------------------------------------------------------------------
# Derived values (do not edit; change the inputs above)
# --------------------------------------------------------------------------
def hip_positions():
    """Hip pitch axis centres in the body frame, keyed FL, FR, BL, BR."""
    x, y, z = BODY_LENGTH / 2, BODY_WIDTH / 2, -LEG_PIVOT_OFFSET_H
    return {"FL": (x, y, z), "FR": (x, -y, z), "BL": (-x, y, z), "BR": (-x, -y, z)}


def zero_pose_crank_half_angle_deg():
    """Half the angle between the two cranks at LEG_ZERO_REACH."""
    c, d, r = LEG_UPPER_LINK_C, LEG_LOWER_LINK_D, LEG_ZERO_REACH
    cos_delta = (c * c + r * r - d * d) / (2 * c * r)
    return degrees(atan2(sqrt(1 - cos_delta**2), cos_delta))


FOOT_GROUND_CLEARANCE = (
    STANDING_HEIGHT_NOM - LEG_PIVOT_OFFSET_H - LEG_ZERO_REACH - FOOT_BALL_DIAMETER / 2
)
TORSO_CLEARANCE_NOM = STANDING_HEIGHT_NOM - BODY_HEIGHT / 2   # chassis floor -> ground

# Ball centre, outboard of the rear distal link mid-plane (decisions D7).
FOOT_LATERAL_OFFSET = LINK_THICK / 2 + FOOT_SPIGOT_LEN + FOOT_CUP_THICK + FOOT_BALL_DIAMETER / 2

# Hip block station along X (decisions D10). Ab/ad drive stations: abad_drive() (D15).
HIP_BLOCK_X0 = CHASSIS_CORE_LENGTH / 2
ABAD_BOSS_X0 = HIP_BLOCK_X0 - ABAD_BOSS_AFT_EXT   # 114.0 mm: aft face of extended 6801 boss & under-core saddle (OPUS-R4-4)
ABAD_BOSS_TOTAL_L = ABAD_BOSS_AFT_EXT + ABAD_BOSS_L  # 62.0 mm overall boss length (57.0 mm 6801 c-to-c span)
ABAD_BEARING_SPAN = ABAD_BOSS_TOTAL_L - BEARING_6801[2]  # 57.0 mm 6801 bearing centre-to-centre span (NEON-R5-5)
SMALL_DRUM_HUB_TO_CORE_MID = SMALL_DRUM_HUB_LEN + SMALL_DRUM_FLANGE_T + SMALL_DRUM_WRAPS * ROPE_GROOVE_PITCH / 2

# Pitch stack along Y, left leg (decisions D11). From the inboard face of the
# front crank: crank A | gap | drum B (front distal link in the same plane,
# outside the rim) | crank B | gap | rear distal link. The 5-bar stack is
# centred on LINK_PLANE_Y (spec e); drum A sits just inboard of crank A.
PITCH_STACK_W = 3 * LINK_THICK + LARGE_DRUM_RIM_THICK + 2 * LINK_PLANE_GAP
CRANK_A_Y0 = LINK_PLANE_Y - PITCH_STACK_W / 2
PITCH_DRUM_INNER_Y = CRANK_A_Y0 - LARGE_DRUM_RIM_THICK      # drum A inboard face
DRUM_B_Y0 = CRANK_A_Y0 + LINK_THICK + LINK_PLANE_GAP
DISTAL_FRONT_Y0 = DRUM_B_Y0 + (LARGE_DRUM_RIM_THICK - LINK_THICK) / 2
CRANK_B_Y0 = DRUM_B_Y0 + LARGE_DRUM_RIM_THICK
DISTAL_REAR_Y0 = CRANK_B_Y0 + LINK_THICK + LINK_PLANE_GAP
PITCH_STACK_Y1 = DISTAL_REAR_Y0 + LINK_THICK
KNEE_SPACER_L = DISTAL_REAR_Y0 - (DISTAL_FRONT_Y0 + LINK_THICK)
FOOT_CENTRE_Y = DISTAL_REAR_Y0 + LINK_THICK / 2 + FOOT_LATERAL_OFFSET
FOOT_ABAD_OFFSET = FOOT_CENTRE_Y - ABAD_AXIS_Y   # lateral foot offset used by IK and sim

# Pitch motors (decisions D12). Clock angle around the pitch axis in the pitch
# plane: 0 = straight down, +90 = forward. Front carriers use these values;
# rear carriers are mirrored fore-aft, so a motor at psi sits at 360 - psi.
PITCH_MOTOR_A_CLOCK_DEG = 125.0
PITCH_MOTOR_B_CLOCK_DEG = 170.0
PITCH_MOTOR_CLEARANCE_MIN = 2.0    # swept motor body to any static part
PITCH_MOTOR_GAP_MIN = 3.0          # between the two pitch motor bodies
PITCH_LINK_WINDOW_DEG = (119.0, 241.0)   # link-free clock window under the coupled limits
ROPE_PLANE_A_Y = PITCH_DRUM_INNER_Y + LARGE_DRUM_RIM_THICK / 2
ROPE_PLANE_B_Y = DRUM_B_Y0 + LARGE_DRUM_RIM_THICK / 2
PITCH_MOTOR_PLATE_T = ABAD_MOTOR_PLATE_T
PITCH_MOTOR_PLATE_Y1 = ROPE_PLANE_A_Y - SMALL_DRUM_HUB_TO_CORE_MID - ABAD_DRUM_GAP
PITCH_MOTOR_FACE_Y = PITCH_MOTOR_PLATE_Y1 - PITCH_MOTOR_PLATE_T   # mount face; bodies run inboard
SMALL_DRUM_B_HUB_EXT = ROPE_PLANE_B_Y - ROPE_PLANE_A_Y          # extra hub on joint B's small drum
SMALL_DRUM_OUTBOARD_PIN_D = BEARING_693[0]                       # stub into a 693 on a carrier bracket

# Small drum shaft fit and outboard support (decisions D14). Built from the
# motor end: hub (+ SMALL_DRUM_B_HUB_EXT on joint B), flange, core, flange, boss.
SMALL_DRUM_SHAFT_ENGAGE = MOTOR_SHAFT_LEN - PITCH_MOTOR_PLATE_T - ABAD_DRUM_GAP
SMALL_DRUM_B_BORE_DEPTH = 25.5                                  # max open 5 mm ID depth inside 8x5 steel sleeve (1.05 mm inboard of cross hole); standard D36 path (a) 12 mm shaft engages SMALL_DRUM_SHAFT_ENGAGE = 7.0 mm (OPUS-R4-3)
SMALL_DRUM_B_SLEEVE_OD = 8.0                                    # bonded 8 mm OD x 5 mm ID seamless 304 SS reinforcement sleeve (17.5 mm on Drum A, 35.5 mm on Drum B; NEON-R4-4/CARBON-R4-2/NEON-R6-3)
SMALL_DRUM_B_SLEEVE_ID = 5.0
SMALL_DRUM_B_SLEEVE_BORE_D = SMALL_DRUM_B_SLEEVE_OD             # 8.00 mm nominal bore (reamed 8.0 H7 slip/transition fit + plastic-rated structural 2-part epoxy ONLY — never anaerobic methacrylate retaining compound on PET-CF; avoids 55 MPa press-fit hoop stress, OPUS-R5-4 / OPUS-R8-2)
SMALL_DRUM_B_SLEEVE_MAX_INTERF_MM = 0.015                       # max residual diametral interference after 8.0 mm H7 reaming (<= 8.3 MPa hoop; 0.0 MPa nominal slip fit)
SMALL_DRUM_B_BUSHING_CLEAR_MM = 0.02                            # 5x3 mm 304 SS dowel bushing lapped to 0.01-0.03 mm diametral slip fit inside 5.0 mm sleeve bore + epoxy or Loctite 638 with SF 7649 activator (steel-in-steel only; OPUS-R5-4 / OPUS-R8-2)
SMALL_DRUM_BOSS_D = 12.0                                        # outboard dowel boss OD on all 12 small drums (2.00 mm PET-CF wall around 8.00 mm sleeve bore; NEON-R6-3)
SMALL_DRUM_B_BOSS_D = SMALL_DRUM_BOSS_D                         # 12.0 mm outboard boss OD on joint B
JOINT_A_693_STIFFNESS_FLOOR_N_PER_MM = 450.0                    # carrier Joint A 693 printed stiffness gate floor (FL live 532.3 N/mm; m13)
JOINT_B_693_STIFFNESS_FLOOR_N_PER_MM = 400.0                    # carrier Joint B 693 printed stiffness gate floor (FL/FR live 423.6/422.8 N/mm; coupled to small-drum beam gate, m13)
ABAD_693_STIFFNESS_FLOOR_N_PER_MM = 450.0                       # hip ab/ad 693 printed stiffness gate floor (live h=2.0 493.1/529.2, h=1.5 487.9/482.6 N/mm; coupled to Drum A beam gate, NEON-R11-1 / OPUS-R11-2 / NEON-R12-3 / OPUS-R13-1)
SMALL_DRUM_B_HUB_STEP_Z = SMALL_DRUM_HUB_LEN + 1.0              # z = 5.0 mm: above set-screw boss & M3 bolt heads
SMALL_DRUM_B_HUB_UPPER_D = 16.0                                 # stepped upper hub OD on joint B (clears M3 heads & 20.5 mm flange)
SMALL_DRUM_SET_SCREW_Z = SMALL_DRUM_HUB_LEN / 2                  # from the motor end
SMALL_DRUM_BOSS_L = 3.0
SMALL_DRUM_DOWEL_D = SMALL_DRUM_OUTBOARD_PIN_D                   # 3 mm hardened steel dowel
SMALL_DRUM_DOWEL_L = 12.0
SMALL_DRUM_DOWEL_HOLE_D = SMALL_DRUM_DOWEL_D - 0.1               # press fit in the print
SMALL_DRUM_DOWEL_PRESS_DEPTH = 6.5
SMALL_DRUM_DOWEL_PROTRUSION = SMALL_DRUM_DOWEL_L - SMALL_DRUM_DOWEL_PRESS_DEPTH
OUTBOARD_BEARING_GAP = 0.5                                       # boss end to the 693 face


def small_drum_length(hub_ext=0.0):
    """Overall small drum length, motor end to boss end (D14)."""
    return (SMALL_DRUM_HUB_LEN + hub_ext + 2 * SMALL_DRUM_FLANGE_T
            + SMALL_DRUM_WRAPS * ROPE_GROOVE_PITCH + SMALL_DRUM_BOSS_L)


def joint_pose_allowed(q_a_deg, q_b_deg, end=None):
    """True if a crank pose is inside the per-joint and coupled limits (D12).

    With end 'front' or 'rear' the toward-centre limit applies too (D19). The
    firmware, simulator and leg workspace checks pass the end; end=None gives
    the superset that the carrier and hip sweeps use.
    """
    half = zero_pose_crank_half_angle_deg()
    spread = 2 * half + q_a_deg - q_b_deg
    direction = (q_a_deg + q_b_deg) / 2
    inside = (
        abs(q_a_deg) <= JOINT_A_RANGE_DEG
        and abs(q_b_deg) <= JOINT_B_RANGE_DEG
        and JOINT_SPREAD_MIN_DEG <= spread <= JOINT_SPREAD_MAX_DEG
        and abs(direction) <= LEG_DIRECTION_MAX_DEG
    )
    if not inside:
        return False
    if end is None:
        return True
    if end == "front":
        return direction >= -LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG
    if end == "rear":
        return direction <= LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG
    raise ValueError(f"end must be 'front', 'rear' or None, not {end!r}")


def pitch_motor_clock_deg(end, joint):
    """Body-frame clock of a pitch motor (D12). end: 'front'/'rear'; joint: 'A'/'B'."""
    psi = PITCH_MOTOR_A_CLOCK_DEG if joint == "A" else PITCH_MOTOR_B_CLOCK_DEG
    return psi if end == "front" else 360.0 - psi


def pitch_drum_sector_offset_deg(end, joint):
    """Motor direction relative to the crank arm at the zero pose, clock sense,
    wrapped to (-180, 180]. The large drum sector is centred on it (D13)."""
    half = zero_pose_crank_half_angle_deg()
    crank = half if joint == "A" else -half
    off = (pitch_motor_clock_deg(end, joint) - crank) % 360.0
    return off - 360.0 if off > 180.0 else off


# Ab/ad drives (decisions D15). Front-end body-frame x; the rear ends are
# mirrored fore-aft (x -> -x), including the hip block. side: +1 left, -1 right.
ABAD_DRIVE_CLOCK_DEG = 197.5                  # ab/ad motor clock, from +Y toward +Z (left leg)
ABAD_DRIVE_DRUM_X0 = {1: 215.0, -1: 225.0}    # ab/ad large drum aft face, staggered L/R
ABAD_DRIVE_FACING = {1: -1, -1: 1}            # motor body runs aft (-1) or forward (+1) of its drum
ABAD_DRIVE_CLEARANCE_MIN = 2.0


def abad_drum_sector(side):
    """(centre_deg, half_deg) for the asymmetric ab/ad large drum sector in its sketch frame (NEON-R5-2):
    tensioning end keeps full LARGE_DRUM_ANCHOR_LAND_DEG (15 deg); fixed end next to the pitch motors uses
    ABAD_DRUM_FIXED_LAND_DEG (5 deg = 1.60 deg cylindrical rim groove past the -30 deg extreme tangent before
    the 3.40 deg cap), clearing Pitch Motors A & B so all 4 carriers retain 6/6 intact hex-socket walls."""
    clock = ABAD_DRIVE_CLOCK_DEG if side > 0 else 180.0 - ABAD_DRIVE_CLOCK_DEG
    trim = LARGE_DRUM_ANCHOR_LAND_DEG - ABAD_DRUM_FIXED_LAND_DEG
    return clock + side * (trim / 2.0), ABAD_DRUM_SECTOR_DEG / 2.0


def abad_drive(side):
    """Ab/ad drive layout for one side at the front end (D15)."""
    x0 = ABAD_DRIVE_DRUM_X0[side]
    rope = x0 + LARGE_DRUM_RIM_THICK / 2
    s = ABAD_DRIVE_FACING[side]
    plate_inner = rope + s * (SMALL_DRUM_HUB_TO_CORE_MID + ABAD_DRUM_GAP)
    a = radians(ABAD_DRIVE_CLOCK_DEG)
    return {
        "drum_x0": x0,
        "rope_x": rope,
        "facing": s,
        "plate_inner_x": plate_inner,                       # motor plate face toward the drum
        "motor_face_x": plate_inner + s * ABAD_MOTOR_PLATE_T,  # body spans face .. face + s * MOTOR_HEIGHT
        "motor_y": side * (ABAD_AXIS_Y + CAPSTAN_CENTRE_DIST * cos(a)),
        "motor_z": ABAD_AXIS_Z + CAPSTAN_CENTRE_DIST * sin(a),
    }


# Hip block ab/ad drive frame (decisions D16). Front-end body frame.
HIP_SPINE_HALF_W = 14.0           # central spine |y| <= this; no ab/ad rim reaches |y| < 20.3
HIP_SPINE_Z0 = -26.0              # about 4.3 mm above the left ab/ad motor
HIP_SPINE_Z1 = -6.0               # below the ToF field of view at the spine's front end
ABAD_PLATE_WEB_Y_IN = 3.0         # web inner edge past y = 0 (opposite centreline), 100% inside the spine
ABAD_PLATE_WEB_W = HIP_SPINE_HALF_W + ABAD_PLATE_WEB_Y_IN   # 17 mm web seated flush under the spine (zero overhang)
ABAD_PLATE_WEB_Z0 = -45.0         # web bottom, inside the plate disc and 2 mm above the upper M3 motor washers
ABAD_PLATE_GUSSET_T = 5.0         # drum-side web thickening above the motor bolts/flange (9 mm total neck along X)
HIP_DORSAL_X1 = 204.0             # dorsal spine box end X (tapers to z=HIP_SPINE_Z1 at x=220, >= 10 deg clear of ToF FOV)
HIP_DORSAL_RAMP_X1 = 220.0
HIP_DORSAL_Z1 = 6.0               # dorsal spine top Z (aft of ToF sensor; clears ToF mount & carriers)
HIP_PORTAL_WALL_Y_IN = 2.5        # inner |y| face of cross-tied 693-to-opposite-plate shear walls (clears M3 washers >= 1.5 mm)
HIP_PORTAL_WALL_Z0 = -78.0        # bottom of cross-tied shear walls (eliminates z = -45 mm 4 mm motor-plate hinge)
HIP_PORTAL_COLLAR_Y_OUT = 18.5    # outer |y| wrap around each ab/ad 693 housing
HIP_PORTAL_COLLAR_Z0 = -67.0
HIP_KEEL_Z0 = -65.0               # deepened lower longitudinal keel on -Y side from end plate into right 693 shear wall (clears left motor by 2.3 mm)
HIP_OUTBOARD_STRUT_EXTRA_D = 2.0  # deeper lower 693 strut (8.0 mm radial depth, keeping 8.0 mm width clear of M3 washers)
# Outboard 693 support for each ab/ad small drum: a strut parallel to X from the
# motor plate to a bearing housing past the drum's dowel boss. Clock around the
# small drum axis, from +Y toward +Z, left side (right side mirrored).
OUTBOARD_STRUT_CLOCK_DEG = 260.0
OUTBOARD_STRUT_R0 = SMALL_DRUM_FLANGE_D / 2 + 4.25   # 4.25 mm past the flanges
OUTBOARD_STRUT_R1 = OUTBOARD_STRUT_R0 + 6.0
OUTBOARD_STRUT_W = 8.0
PITCH_A_STRUT_DEPTH = 13.0        # radial depth of joint A's 693 strut (catches A-B bridge clear of M3 washers)
PITCH_A_STRUT_W = 12.0            # tangential width of joint A's 693 spine
PITCH_A_CHEEK_INNER = 14.5        # inner face of twin cheek gussets flanking Motor A (> 13.84 mm M3 washer + 1.5 mm)
PITCH_A_CHEEK_NEG_T = 4.5         # thickness of Joint A -v_a cheek (clears Crank A by >= 2.5 mm over all D12/D19 poses)
PITCH_A_CHEEK_POS_T = 8.0         # thickness of Joint A +v_a cheek (Motor-B side, tied into A-B bridge)
PITCH_A_CHEEK_U0_LOW = -16.0      # Joint A low cheek shoulder overlap with boss-motor arm
PITCH_A_CHEEK_U0_HI = 5.0         # Joint A upper cheek edge (y > CARRIER_PITCH_BOSS_Y1, clears Rope A by > 5 mm)
PITCH_A_PORTAL_U0 = -2.0          # Joint A top portal cross-bridge -u_a edge (clears Crank A at v_a=-19.0 by >= 2.5 mm)
PITCH_A_PORTAL_U1 = 5.0           # Joint A top portal cross-bridge +u_a edge (clears M3 bolt heads by 1.09 mm)
PITCH_A_REAR_TIE_DEPTH = 9.0      # full-height rear flange tying Joint A cheeks into its spine
PITCH_B_STRUT_DEPTH = 26.0        # radial depth of joint B's in-plane 693 spine along +u_b (|u_b . n| = 0)
PITCH_B_STRUT_W = 12.0            # tangential width of joint B's 693 spine
PITCH_B_CAP_NECK_W = 10.5         # housing-to-spine cap width at y=brg0..back (clears M3 socket heads by 0.84 mm, washers by 0.09 mm axial drop)
PITCH_STRUT_BRIDGE_R = 23.5       # radial station of A-to-B bridge chord (clears M3 motor washers by >= 2.6 mm)
PITCH_STRUT_BRIDGE_T = 8.0        # thickness of A-to-B triangulation bridge wall (seated on full-chord base plate)
PITCH_B_CHEEK_INNER = 14.5        # inner face of twin cheek gussets (> 13.84 mm M3 washer + 1.5 mm radial clearance)
PITCH_B_CHEEK_T = 8.0             # thickness of each full-height ramped cheek gusset flanking Motor B
PITCH_B_CHEEK_OFFSET = PITCH_B_CHEEK_INNER + PITCH_B_CHEEK_T / 2   # 18.5 mm +/-v_b centreline of twin cheeks
PITCH_B_CHEEK_U0_LOW = -18.0      # low cheek shoulder (y<=CARRIER_PITCH_BOSS_Y1) overlaps flared boss-motor arm
PITCH_B_CHEEK_U0_RAMP = -8.0      # start of smooth cheek ramp at y=CARRIER_PITCH_BOSS_Y1 (eliminates 90 deg notch)
PITCH_B_CHEEK_U0_HI = 2.0         # upper cheek edge (y=126..stB.back, clears Rope B by > 3.5 mm)
PITCH_B_CHEEK_Y_RAMP = 126.0      # Y station where cheek ramp meets upper vertical edge below Rope B
PITCH_B_PORTAL_BRIDGE_U = 9.0     # u_b width of closed portal cross-bridge at y=brg0..back (clears M3 heads by 1.59 mm)
PITCH_B_REAR_TIE_DEPTH = 14.0     # full-height rear flange tying both cheeks solidly into Joint B's spine to stB.back
PITCH_B_BYPASS_HALF_W = 36.0      # +/-v_b half-width of continuous boss-to-Motor-B bypass beams
PITCH_B_NEG_BYPASS_W = 43.0       # forward (-v_b) inboard bypass extension compensating upper aft M4 relief pocket (NEON-R4-1)
PITCH_B_INBOARD_U0 = -86.0        # inboard bypass beam root U behind pitch boss centre
PITCH_B_INBOARD_U1 = 36.0         # inboard bypass beam tip U past Motor B
PITCH_AB_INBOARD_W = 32.0         # inboard bridge web width tying Motor A and Motor B at y = CARRIER_PITCH_BOSS_Y0..PITCH_MOTOR_FACE_Y
PITCH_BOSS_INBOARD_COLLAR_R = 24.0  # inboard reinforcement collar around pitch boss (y = CARRIER_PITCH_BOSS_Y0..PITCH_MOTOR_FACE_Y)
PITCH_WEB_INBOARD_CUT_MARGIN = 2.0  # radial trim margin around 56 mm OD pitch motor bodies for inboard ribs
PITCH_WEB_A_INBOARD_R1 = 74.0     # Joint A inboard rib reach (trimmed around 56 mm motor bodies)
PITCH_WEB_A_INBOARD_W = 40.0
PITCH_WEB_A_OUTBOARD_W = 42.0     # Joint A outboard boss-to-motor web width (y <= CARRIER_PITCH_BOSS_Y1)
PITCH_WEB_OUTBOARD_R1 = 66.0      # outboard boss-to-motor web thickening (clears M3 washers by >= 2.6 mm)
PITCH_A_SETSCREW_WIN_DEG = (195.0, 260.0)  # radial coaxial hex-key access window on Small Drum A (local u_a/v_a deg)
PITCH_B_SETSCREW_WIN_DEG = (122.0, 168.0)  # radial coaxial hex-key access window on Small Drum B (local u_b/v_b deg, >= 40 deg open)
PITCH_SETSCREW_WIN_Y0 = 103.5     # floor of set-screw hex-key window (1.4 mm below 1.7 mm key at y=105.75, keeping 4.75 mm plate)
OUTBOARD_HOUSING_R = BEARING_693[1] / 2 + 3.0
OUTBOARD_HOUSING_WALL = 2.0       # shoulder wall behind the 693
OUTBOARD_SHOULDER_D = 5.5         # passes the dowel and inner ring, holds the outer ring
HIP_DRIVE_CLEARANCE_MIN = 1.5     # hip block to the small drum flanges
ROPE_STRAND_MARGIN = 1.0          # hip block to the ab/ad rope strands

# Leg carriers (decisions D17). Front end, left leg; side -1 builds the right
# carriers, and the rear carriers are the front ones mirrored fore-aft.
CARRIER_X0 = HIP_BLOCK_X0 + ABAD_BOSS_L + 0.5     # hub aft face, 0.5 mm ahead of the hip boss (applied for z <= CARRIER_HUB_TRIM_Z)
CARRIER_6801_STEP_D = 13.7                        # integral inner-ring standoff boss OD in SKF 61801-2RS1 da [13.6, 13.8] mm (clears seal lip land d2 ~ 14.1 mm; m5)
CARRIER_6801_STEP_L = CARRIER_X0 - (HIP_BLOCK_X0 + ABAD_BOSS_L)  # 0.5 mm axial standoff bearing only on front 6801 inner ring
CARRIER_UPPER_X0 = HIP_BLOCK_X0 + HIP_BLOCK_PLATE_T + 1.0  # 169.0 mm: >= 1.0 mm axial running gap to stationary hip end plate (x = 168.0 mm; NEON-R4-1 / CARBON-R4-1)
CARRIER_M4_POCKET_X1 = HIP_BLOCK_X0 + HIP_BLOCK_PLATE_T + M4_WASHER_T + M4_HEAD_H + 1.8  # 174.6 mm: clears upper M4x25 head + DIN 125 washer by >= 1.8 mm across +/-30 deg
CARRIER_M4_POCKET_Y1 = 89.0                       # inboard |y| bound of upper M4 fastener relief pocket (bolt reaches |y| = 87.0 mm at +/-30 deg)
CARRIER_M4_POCKET_Z0 = 46.8                       # lower Z bound of upper M4 fastener relief pocket in carrier frame
CARRIER_M4_POCKET_Z1 = 63.5                       # upper Z bound of upper M4 fastener relief pocket in carrier frame
CARRIER_HUB_TRIM_Z = -8.0                         # Z ceiling for the CARRIER_X0 hip-boss cut (hip boss spans z = [-50, -20])
CARRIER_HUB_R = ABAD_ENVELOPE_R                   # ab/ad hub and ab/ad drum hub radius
# Boss around the pitch shaft seat. Must differ from CARRIER_HUB_R: two equal
# cylinders on crossing axes meet tangentially and break the boolean (D17).
CARRIER_PITCH_BOSS_R = 17.5
CARRIER_PITCH_BOSS_Y0 = ABAD_AXIS_Y - 14.0
CARRIER_PITCH_BOSS_Y1 = PITCH_DRUM_INNER_Y - 1.0
CARRIER_WEB_W = 20.0                              # webs in the pitch motor plate
PITCH_MOTOR_PLATE_DISC_D = ABAD_MOTOR_PLATE_D
PITCH_SHAFT_Y0 = CARRIER_PITCH_BOSS_Y0 + 2.0      # 20 mm pitch shaft, inboard end
PITCH_COLLAR_CLEAR = 0.5                          # axial gap between rotating Crank B and stationary shaft collar
PITCH_COLLAR_OD = 32.0                            # DIN 705 Form A 20 mm bore collar OD (M6 set screw at mid-width)
PITCH_COLLAR_L = 14.0                             # DIN 705 Form A 20 mm bore collar width outboard of crank B
PITCH_SHAFT_Y1 = CRANK_B_Y0 + LINK_THICK + PITCH_COLLAR_CLEAR + PITCH_COLLAR_L
PITCH_SHAFT_L = PITCH_SHAFT_Y1 - PITCH_SHAFT_Y0
# Inner-ring axial spacers on the 20 mm pitch shaft: 22 mm OD x 0.9 mm wall tube (20.2 mm ID, slides on the shaft and
# bears only on the stationary 6704-2RS inner ring land ~22.2 mm, clearing seals, drum shoulders and 25.5 mm crank bores).
PITCH_SPACER_OD = 22.0
PITCH_SPACER_ID = 20.2
PITCH_SPACER_INBOARD_L = PITCH_DRUM_INNER_Y - CARRIER_PITCH_BOSS_Y1                      # 1.0 mm: boss to drum A
PITCH_SPACER_INTERNAL_L = LARGE_DRUM_RIM_THICK - 2 * BEARING_6704[2]                     # 1.0 mm: between 6704s in each drum
PITCH_SPACER_CRANK_A_L = DRUM_B_Y0 - (PITCH_DRUM_INNER_Y + LARGE_DRUM_RIM_THICK)         # 9.0 mm: through Crank A
PITCH_SPACER_CRANK_B_L = CRANK_B_Y0 + LINK_THICK + PITCH_COLLAR_CLEAR - (DRUM_B_Y0 + LARGE_DRUM_RIM_THICK)  # 8.5 mm: through Crank B to collar
ABAD_SHAFT_CROSS_HOLE_D = ABAD_SHAFT_D + 0.2      # through the pitch shaft at the axis crossing
ABAD_ECLIP_GROOVE_D = 9.0                         # DIN 6799-9 E-clip groove diameter (for 10-14 mm shafts; m6)
ABAD_ECLIP_GROOVE_W = 1.15                        # DIN 6799-9 groove width m (clip thickness s = 1.1 mm)
ABAD_ECLIP_OD = 18.8                              # DIN 6799-9 free outer diameter d3
ABAD_ECLIP_LAND_MIN = 2.0                         # DIN 6799-9 minimum aft shaft end land n_min
ABAD_AFT_WASHER_OD = 13.7                         # 12 x 13.7 x 0.5 mm inner-ring thrust washer (<= SKF da_max = 13.8 mm; keeps E-clip off 2RS1 seal)
ABAD_AFT_WASHER_T = 0.5
ABAD_SHAFT_X0 = ABAD_BOSS_X0 - 4.0                # 110.0 mm: 102/112 mm shafts, aft land = 4.0 - 0.5 - 1.15 = 2.35 mm >= 2.0 mm (DIN 6799-9 n_min; m6)
ABAD_SHAFT_END_GAP = 3.0                          # shaft end to the ab/ad drum face
ABAD_DRUM_MOTOR_CUT = 2.0                         # ab/ad drum web cut back around the pitch motors
# Length of an ab/ad strand that still rides within margin of its own drum rim.
ABAD_STRAND_TRIM = sqrt((LARGE_DRUM_RIM_R + ROPE_STRAND_MARGIN + ROPE_DIAMETER / 2) ** 2
                        - (CAPSTAN_LARGE_DRUM_D_EFF / 2) ** 2) + 1.0
CARRIER_LINK_CLEARANCE_MIN = PITCH_MOTOR_CLEARANCE_MIN
CARRIER_PART_MARGIN = 1.0

# Battery cradle on top of the e-box (decisions D18, D29). Kobalt 24V 4Ah KB 424-03 pack (D35) lying
# on its side, sliding along Y into the Power Wheels adapter at the +X end.
# The envelope values are approximate: measure the pack and adapter before printing.
BATTERY_ENVELOPE_X = 115.0        # pack height ~80 + adapter ~35
BATTERY_ENVELOPE_Y = 130.0        # pack length, the slide direction
BATTERY_ENVELOPE_Z = 85.0         # pack width, vertical
BATTERY_FIT_CLEAR = 1.0
CRADLE_WALL = 3.0
CRADLE_FLOOR = 3.0
CRADLE_TOP_T = 4.0                # sleeve roof
CRADLE_RAIL_H = 15.0              # air gap over the e-box lid for the Pi 4 fan exhaust (D29)
CRADLE_RAIL_W = 12.0              # two rails along X over the e-box corner posts (D29)
CRADLE_EAR_L = 8.0                # strap ears beyond the open -Y end
CRADLE_STRAP_W = 22.0             # 20 mm hook-and-loop strap
CRADLE_STRAP_SLOT = 3.0
CRADLE_ADAPTER_SLOT_Y = 25.0      # 2x vertical M3 slots in the +X wall for the adapter
CRADLE_ADAPTER_SLOT_L = 20.0
BATTERY_CABLE_HOLE_X = 50.0       # through the cradle floor and the e-box lid (D29)
BATTERY_CABLE_HOLE_D = 14.0
MASS_BATTERY_ADAPTER = 0.12       # approx.
TORSO_GROUND_CLEARANCE_MIN = 150.0   # spec acceptance check 6
CRADLE_LEG_CLEARANCE_MIN = 2.0
CRADLE_Z_BOTTOM = BODY_HEIGHT / 2 + EBOX_HEIGHT + EBOX_LID_THICK + CRADLE_RAIL_H   # sleeve underside (D29)
CRADLE_Z_TOP = CRADLE_Z_BOTTOM + CRADLE_FLOOR + BATTERY_ENVELOPE_Z + BATTERY_FIT_CLEAR + CRADLE_TOP_T
# Tie pads on the outside of the +X wall for the main switch (D42, D47, D53): cable ties through a tunnel
# along Y hold the XT90-S fixed half, its lead pair and the fuse holder, so a pull on the key lands on the
# wall and not on the lead through the lid hole.
KEY_TIE_PAD_W = 24.0              # along Y; an XT90-S housing is about 21 mm wide
KEY_TIE_PAD_H = 10.0              # along Z
KEY_TIE_PAD_T = 4.5               # proud of the wall
KEY_TIE_SLOT_W = 5.5              # tunnel for a 4.8 mm cable tie
KEY_TIE_SLOT_T = 2.0              # tunnel depth, against the wall's outer face
# Pad centres (y, height above the sleeve underside): the fixed half (two ties), its lead pair, the fuse
# holder (two ties).
KEY_TIE_PADS = ((0.0, 64.0), (0.0, 50.0), (0.0, 22.0), (45.0, 50.0), (45.0, 22.0))
KEY_PART_T = 14.0                 # fixed half or fuse holder in front of a pad, for the clearance checks
KEY_TOP_Z = 130.0                 # the key's loop above the sleeve underside: fixed half, male half, loop
FUSE_LEAD_MAX = 150.0             # unfused positive, adapter to the 40 A fuse (docs/wiring.md section 1, D53)


def rad(deg):
    return radians(deg)
