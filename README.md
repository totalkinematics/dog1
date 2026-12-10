# dog1 (tkdog)

A standalone quadruped robot dog: 4 legs, **12 actuated joints** (ab/ad, front
crank, rear crank per leg), coaxial 5-bar legs driven by 9.6:1 rope capstans,
low-KV pancake motors on MKS XDrive Mini FOC drivers, a Teensy 4.1 main
controller, and a Raspberry Pi 4 that streams the front camera to a browser
app. Everything here (CAD, drawings, firmware, simulator, app) is original
work; no files from the reference designs were used.

The design brief is `docs/spec.md`. Every choice the spec left open, every
place it contradicted itself and every owner change is recorded in
`docs/decisions.md` (D1-D59). Read that file before changing anything
structural.

---

## Key numbers

| Item | Value |
|---|---|
| Actuated joints | 12 (3 per leg) |
| Mass (model) | 8.94 kg (bottom-up CAD @ 75% fill + hardware; weigh parts as they arrive, D48, D59) |
| Hip-to-hip | 380 x 180 mm; overall about 579 x 405 mm |
| Standing height | 300 mm (torso reference plane) |
| Joint torque | 9.4 Nm peak at the motor's tested 20.6 A (8.7 Nm by its torque constant; the spec said 12, D39), 9.6:1 capstan, 1 mm Dyneema |
| Trot (simulated) | 2 Hz, 0.43 m/s at a 500 mm/s command |
| BOM, as bought (owned Pi 4 at 0.00) | $2,536.43 (excludes spare motors and shipping, D35, D59) |
| BOM, with the Pi 4 at replacement price | $2,591.43 |
| Budget | $2,200.00 (D34; the spec said $1,500). **Over** once the parts the design needs are listed: the owner's call (D46) |

Recompute the BOM with `uv run python bom/total.py`; do not trust a typed
figure, including the ones above.

---

## Repository layout

| Path | Contents |
|---|---|
| `cad/` | CadQuery source. `parameters.py` holds every dimension, mount and limit; `build_*.py` build and self-check each part group; `export_all.py` writes `stl/` |
| `stl/` | Generated STL and STEP for every printable part, plus `manifest.csv` (quantity, material, bed orientation, `print_status` hold flag) |
| `bom/` | `bom.csv` (part, qty, supplier, link, unit price) and `total.py` (totals, budget check, `--check-links`) |
| `firmware/` | Teensy 4.1 PlatformIO project: CAN drivers, kinematics, joint guard, gait, IMU balance, range sensor stop, foot contact, command watchdog |
| `firmware/pi/` | Raspberry Pi 4 camera streamer and Teensy bridge (`dog1_pi`), systemd unit, `setup_pi.sh` |
| `firmware/host/` | C wrapper that lets the simulator run the firmware's own code |
| `sim/` | MuJoCo model generated from the parameters, walking run, simulated camera, simulator server |
| `app/` | Browser control app (no build step, no npm dependencies) and its Node tests |
| `docs/` | `spec.md`, `decisions.md`, `assembly.md`, `rope_routing.md`, `wiring.md`, `calibration.md`, `safety.md`, `perception.md` |
| `tests/` | pytest acceptance suite |

---

## Set up (macOS or Linux)

Needs `uv`, a C++ compiler (Xcode command line tools on macOS), Node 22+ for
the app, and Chrome or Chromium for the browser-level app test.

```sh
uv sync                              # Python 3.12, CadQuery, MuJoCo, trimesh, websockets
uv tool install platformio           # firmware builds (pio)
```

---

## Build it

1. **Parts.** Measure the parts listed in `docs/calibration.md` section 7,
   update `cad/parameters.py`, then `uv run python cad/export_all.py`. Print
   **only** the 6 parts marked `print_status=PRINTABLE` in `stl/manifest.csv`
   (`cam_mount`, `tof_mount`, `ebox`, `ebox_lid`, `leg_crank`, `leg_foot_cup`;
   measure section 7 parts first for `cam_mount` and `ebox_lid`) — **do not
   print** the 22/28 part types marked `HELD` (`docs/assembly.md` section 1)
   until their open D36/D47/D53/D54/D55/D56/D58/D59 redraws are settled.
2. **Order.** `bom/bom.csv`; confirm the motor (D20) before ordering.
3. **Assemble.** `docs/assembly.md`, then rope the drives with
   `docs/rope_routing.md`.
4. **Wire.** `docs/wiring.md`.
5. **Firmware.** `pio run -d firmware` builds the Teensy image;
   `pio run -d firmware -t upload` flashes it.
6. **Pi 4.** Raspberry Pi OS Bookworm Lite (64-bit) on the microSD, copy
   `firmware/pi` over and run `firmware/pi/setup_pi.sh`, then reboot.
7. **Commission.** `docs/calibration.md`, in the order given in
   `docs/safety.md`. Read `docs/safety.md` before the first power-up.

---

## Run it without hardware

```sh
uv run python sim/sim_server.py            # simulated robot on ws://127.0.0.1:8765
node app/serve.mjs                         # app on http://127.0.0.1:8080/
```

Open the app, press **Arm**, pick **Trot** and drive with W/S/A/D/Q/E or a
gamepad; **Joint** mode gives per-joint sliders. Add `--obstacle 1500` to the
simulator to see the range sensor stop the dog. With the real robot, open
`http://127.0.0.1:8080/?robot=ws://PI_ADDRESS:8765&token=TOKEN` instead; `setup_pi.sh`
writes the token to `/opt/dog1/token` (mode 600, without printing it to stdout;
read it locally on the Pi with `sudo cat /opt/dog1/token`), and the Pi refuses
clients without it (D41).

Other entry points:

```sh
uv run python sim/dog1_sim.py --headless   # 15 s trot, spec check 6 criteria
uv run python sim/virtual_camera.py --test # simulated camera through the /video pipeline
uv run python -m sim.model --check         # model vs firmware kinematics, standing check
```

---

## Acceptance checks

`uv run pytest` runs the suite in `tests/`. It covers the spec's eight checks
(section 6) plus the firmware and app logic. All of it runs without hardware.

| Spec check | How it is run here |
|---|---|
| 1. CAD exports | `cad/export_all.py` into a temporary folder, under 180 s |
| 2. STLs watertight, positive volume, fit 220 x 220 x 250 | trimesh on every STL in `stl/` |
| 3. BOM within $2,200 (D34) | `bom/total.py`: both the as-bought and the replacement total |
| 4. Firmware compiles, 0 warnings, flash under 60% | `pio run -d firmware` |
| 5. App drives the simulated dog and shows a camera frame | Node tests against `sim/sim_server.py`, and headless Chrome loading the app page |
| 6. Trots >= 5 m at >= 0.4 m/s, tilt within 10 deg, clearance > 150 mm | `sim/dog1_sim.py` (15000 steps; see below) |
| 7. No clashes over the joint ranges | the `cad/build_*.py` boolean and swept clash checks |
| 8. Simulated 720p, 120 deg camera feeds the app pipeline | `sim/virtual_camera.py --test` |

**Differences from the spec's wording, all recorded in decisions:**

- **What check 6 proves.** The simulator's joint is a rigid 9.6:1 gear with a
  position actuator: no rope stretch or slip, no motor torque-speed curve,
  bus voltage, current-limit dynamics or driver faults, targets every 1 ms
  rather than 200 Hz over a shared bus, perfect encoders and IMU. The pass is
  also tuned to the 80 Nm/rad stiffness (320 fails 0.4 m/s). Treat "trots at
  0.4 m/s" as open until the hardware does it (D48).
- **Check 6 steps.** `--steps 5000` at the 1 ms timestep is 5 s, and 5 m in
  5 s needs 1.0 m/s, above the gait limit. The run uses 15000 steps; every
  criterion is unchanged (D28).
- **Check 7 range.** The clash sweeps and the firmware's `jointPoseAllowed`
  guard are **per-leg**: they cover the per-joint +/-30/60/60 deg ranges cut
  down by the coupled 5-bar limits (D12) and the toward-centre limit (D19),
  clearing the torso, battery cradle, and same-side front/rear (`FL`/`BL`)
  legs across every allowed pose, and clearing contralateral left/right
  (`FL`/`FR`, `BL`/`BR`) legs by 64.66 mm (including the 4.5 mm proud 6 x 30 mm
  knee dowel pins) across the full **Stand**/**Trot** gait + CoM-shift
  workspace (`cad/build_battery.py`). Simultaneous inward adduction of both
  left and right legs past -23.58 deg ab/ad (-28.56 deg at zero pitch) in
  **Joint** slider mode is not blocked by `jointPoseAllowed` and can collide across the sagittal midline (`docs/safety.md` section 3). The full
  independent +/-60 deg square contains crossed and inverted leg poses that no
  build could clear.
- **Check 5/8 video.** JPEG frames over WebSocket, not H.264 over WebRTC (D25).

### What cannot be checked on this Mac

- **Real hardware of any kind:** the motors, XDrives and CAN bus, the Teensy
  running on the robot, the IMU, range sensor and FSRs, the rope drives,
  printed part strength and creep, and walking on the real robot.
- **Pi 4 specifics:** the picamera2 and hardware encoder path, the real UART3,
  Pi temperature under load. The suite uses a synthetic camera and a
  pseudo-terminal in their place, and measures the streamer's memory on the
  Mac, not on the Pi.
- **BOM links** are only fetched with `bom/total.py --check-links` (network);
  Amazon and Lowe's often refuse scripted requests, so those links show as
  unverified. Prices were not fetched live.

---

## Open gaps

- **Calibration is not stored.** The firmware boots with default joint zeros
  and directions and FSR zeros (`docs/calibration.md` section 0). Do not walk
  the robot on the floor until they are loaded.
- **No homing routine** (spec's stall homing). The joints read right only if
  every joint is within +/-15 deg of the zero pose whenever the drivers or the
  Teensy start (`docs/calibration.md` section 0, D43).
- **Print holds (22 of 28 part types in `stl/manifest.csv` marked `HELD`).**
  Only `cam_mount`, `tof_mount`, `ebox`, `ebox_lid`, `leg_crank` and
  `leg_foot_cup` are `PRINTABLE` today (`docs/assembly.md` section 1). Hold
  printing `chassis_core_front/rear` (D59 elastic-core prying, unkeyed M4
  shear-slip & `x = 0` splice), `hip_block_front/rear` (D36/D47/D54/D59),
  `carrier_fl/fr/bl/br` (D36/D47/D54/D55/D56/D59), `capstan_small_drum_a/b`
  and all eight `capstan_drum_*` pitch drums (D36/D47/D55/D56/D59), the three
  `leg_distal_*` links (D58), and `battery_cradle` (D53 fuse lead 173.5 mm >
  150 mm).
- **Motor shaft.** The MAD 5008 EEE has no output shaft on the mount side.
  The plan is a longer 5 mm shaft, tried on 2 sample motors first (D36).
- **XDrive placement.** Each board straight behind its motor clashes for 10
  of the 12 (every pitch board, both left ab/ad boards; D36). No mount is
  designed.
- The knee spacer, pitch-shaft inner-ring spacers, pitch shaft collar and
  ab/ad shaft clips have no STL; the BOM buys them (`docs/assembly.md`
  section 0, D46, D58, D59).
- **Estimates to measure:** camera lens, battery envelope, motor, Pi 4 SoC
  position (`docs/calibration.md` section 7).
- **Foot contacts** are reported but not used for gait timing.
- **No wireless hardware e-stop** (`docs/safety.md` section 2).

---

## Licence

No licence has been chosen yet; all rights reserved by the owner until one is
added.
