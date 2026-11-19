"""Motor envelope clearance checks (decisions D12, D15, D33).

    uv run python -m cad.check_motor_clearance

Re-runs the D12 and D15 clearances for the current motor envelope
(MOTOR_DIA x MOTOR_HEIGHT at full diameter, plus the ENCODER_MAGNET_D x
ENCODER_MAGNET_H magnet on the far end) and exits non-zero on any failure:

- the gap between the two pitch motors on a carrier;
- the ab/ad drum rim's axial gap to the pitch motor bodies and magnets;
- the ab/ad drum's web trim around the pitch motors never reaching the rope rim;
- every pitch motor, swept through ab/ad +/-30 deg at both ends and on both
  sides, against the hip blocks, core, brackets, e-box, battery cradle and
  ab/ad motors;
- the ab/ad motors (with magnets) against the hip end plate and the body.
"""

import math
import sys

import cadquery as cq
import numpy as np

from cad import build_hip as H
from cad import parameters as P
from cad.build_battery import battery_cradle
from cad.build_chassis import cam_mount, core_half, tof_mount
from cad.build_ebox import ebox

CAP = 20.0
R = P.CAPSTAN_CENTRE_DIST
XH = P.BODY_LENGTH / 2
ZA = P.ABAD_AXIS_Z
MAG_R = P.ENCODER_MAGNET_D / 2
ANGLES = np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 7)


def _bbgap(a, b) -> float:
    gx = max(a.xmin - b.xmax, b.xmin - a.xmax, 0.0)
    gy = max(a.ymin - b.ymax, b.ymin - a.ymax, 0.0)
    gz = max(a.zmin - b.zmax, b.zmin - a.zmax, 0.0)
    return math.sqrt(gx * gx + gy * gy + gz * gz)


def _min_dist(shape, statics: dict) -> tuple[float, str]:
    sb = shape.BoundingBox()
    best = (CAP, "none")
    for name, s in statics.items():
        if _bbgap(sb, s.BoundingBox()) >= best[0]:
            continue
        d = 0.0 if shape.intersect(s).Volume() > 0.01 else shape.distance(s)
        if d < best[0]:
            best = (d, name)
    return best


def pitch_motor(end: str, side: int, joint: str):
    """Pitch motor body plus magnet at ab/ad 0. The body runs inboard of the mount face."""
    psi = math.radians(P.pitch_motor_clock_deg(end, joint))
    x = (XH if end == "front" else -XH) + R * math.sin(psi)
    z = ZA - R * math.cos(psi)
    face, h, mh = P.PITCH_MOTOR_FACE_Y, P.MOTOR_HEIGHT, P.ENCODER_MAGNET_H
    y0, y1 = sorted((side * (face - h), side * face))
    body = cq.Solid.makeCylinder(P.MOTOR_DIA / 2, y1 - y0, cq.Vector(x, y0, z), cq.Vector(0, 1, 0))
    m0, m1 = sorted((side * (face - h - mh), side * (face - h)))
    return body.fuse(cq.Solid.makeCylinder(MAG_R, m1 - m0, cq.Vector(x, m0, z), cq.Vector(0, 1, 0)))


def abad_motor_with_magnet(side: int):
    v = H.drive_stations(side)
    lo, hi = sorted(v["motor"])
    if v["facing"] < 0:
        mag = (lo - P.ENCODER_MAGNET_H, lo)
    else:
        mag = (hi, hi + P.ENCODER_MAGNET_H)
    body = H.abad_motor(side)
    return body.fuse(H._xcyl(mag[0], mag[1], v["motor_y"], v["motor_z"], MAG_R))


def pitch_motor_gap() -> float:
    sep = math.radians(P.PITCH_MOTOR_B_CLOCK_DEG - P.PITCH_MOTOR_A_CLOCK_DEG)
    return 2 * R * math.sin(sep / 2) - P.MOTOR_DIA


def rim_study() -> tuple[float, float, int]:
    """Axial gaps from the ab/ad rim to the pitch motor bodies and magnets, and the
    number of rim samples the drum's web trim around the pitch motors would remove."""
    half = P.ABAD_DRUM_SECTOR_DEG / 2
    th = np.radians(np.linspace(P.ABAD_DRIVE_CLOCK_DEG - half, P.ABAD_DRIVE_CLOCK_DEG + half, 1201))
    y_body0 = P.PITCH_MOTOR_FACE_Y - P.MOTOR_HEIGHT
    body_gap = mag_gap = CAP
    cut = 0
    for side in (1, -1):
        x0 = P.abad_drive(side)["drum_x0"]
        for r in np.linspace(P.LARGE_DRUM_RIM_R - P.LARGE_DRUM_RIM_BAND, P.LARGE_DRUM_RIM_R, 9):
            for x in np.linspace(x0, x0 + P.LARGE_DRUM_RIM_THICK, 5):
                y = P.ABAD_AXIS_Y + r * np.cos(th)
                w = r * np.sin(th)
                u = x - XH
                for j in "AB":
                    psi = math.radians(P.pitch_motor_clock_deg("front", j))
                    d = np.hypot(u - R * math.sin(psi), w + R * math.cos(psi))
                    near = d < P.MOTOR_DIA / 2 + 2.0
                    if near.any():
                        body_gap = min(body_gap, float((y_body0 - y[near]).min()))
                    near_m = d < MAG_R + 2.0
                    if near_m.any():
                        mag_gap = min(mag_gap, float((y_body0 - P.ENCODER_MAGNET_H - y[near_m]).min()))
                    trim = (d < P.MOTOR_DIA / 2 + P.ABAD_DRUM_MOTOR_CUT) & (y > y_body0 - P.ABAD_DRUM_MOTOR_CUT)
                    cut += int(trim.sum())
    return body_gap, mag_gap, cut


def swept_pitch_clearance() -> tuple[float, str]:
    hip_f = H.hip_block_front().val()
    ab = {s: abad_motor_with_magnet(s) for s in (1, -1)}
    eb = ebox().val().translate(cq.Vector(0, 0, P.BODY_HEIGHT / 2))
    cr = battery_cradle().val()
    statics = {
        "front": {"hip block": hip_f, "core": core_half(True).val(), "camera bracket": cam_mount().val(),
                  "ToF bracket": tof_mount().val(), "e-box": eb, "battery cradle": cr,
                  "left ab/ad motor": ab[1], "right ab/ad motor": ab[-1]},
        "rear": {"hip block": hip_f.mirror("YZ"), "core": core_half(False).val(), "e-box": eb,
                 "battery cradle": cr, "left ab/ad motor": ab[1].mirror("YZ"),
                 "right ab/ad motor": ab[-1].mirror("YZ")},
    }
    worst = (CAP, "none")
    for end in ("front", "rear"):
        for side in (1, -1):
            ya = side * P.ABAD_AXIS_Y
            for j in "AB":
                base = pitch_motor(end, side, j)
                for a in ANGLES:
                    m = base.rotate(cq.Vector(0, ya, ZA), cq.Vector(1, ya, ZA), float(a))
                    d, who = _min_dist(m, statics[end])
                    if d < worst[0]:
                        worst = (d, f"{end} {'left' if side > 0 else 'right'} motor {j} vs {who} @ ab/ad {a:+.0f}")
    return worst


def abad_motor_clearance() -> tuple[float, float, float, str]:
    """Gap from the ab/ad motors (with magnets) to the hip end plate; their overlap with the
    hip block they bolt to (contact is by design, so only volume counts); and their gap to
    the other body parts, with the closest one named."""
    plate_x1 = P.HIP_BLOCK_X0 + P.HIP_BLOCK_PLATE_T
    hip = H.hip_block_front().val()
    statics = {"core": core_half(True).val(), "ToF bracket": tof_mount().val(),
               "camera bracket": cam_mount().val()}
    ends = []
    overlap = 0.0
    body = (CAP, "none")
    for side in (1, -1):
        m = abad_motor_with_magnet(side)
        ends.append(m.BoundingBox().xmin - plate_x1)
        overlap = max(overlap, m.intersect(hip).Volume())
        d, who = _min_dist(m, statics)
        if d < body[0]:
            body = (d, f"{'left' if side > 0 else 'right'} ab/ad motor vs {who}")
    return min(ends), overlap, body[0], body[1]


def main() -> int:
    gap = pitch_motor_gap()
    body_gap, mag_gap, cut = rim_study()
    swept, who = swept_pitch_clearance()
    plate, hip_overlap, body, body_who = abad_motor_clearance()
    print(f"motor envelope {P.MOTOR_DIA:.1f} x {P.MOTOR_HEIGHT:.1f} mm + magnet {P.ENCODER_MAGNET_D:.0f} x {P.ENCODER_MAGNET_H:.1f} mm")
    print(f"pitch motor gap {gap:.2f} mm; ab/ad rim axial gap to pitch bodies {body_gap:.2f} mm, to magnets {mag_gap:.2f} mm; "
          f"drum trim reaches {cut} rim samples")
    print(f"worst swept pitch motor clearance {swept:.2f} mm ({who})")
    print(f"ab/ad motors + magnets: {plate:.2f} mm to the hip end plate, {hip_overlap:.3f} mm3 inside the hip block, "
          f"{body:.2f} mm to the other body parts ({body_who})")
    checks = {
        f"pitch motor gap >= {P.PITCH_MOTOR_GAP_MIN}": gap >= P.PITCH_MOTOR_GAP_MIN,
        f"ab/ad rim axial gap to pitch motor bodies >= {P.ABAD_DRIVE_CLEARANCE_MIN}": body_gap >= P.ABAD_DRIVE_CLEARANCE_MIN,
        f"ab/ad rim axial gap to pitch motor magnets >= {P.ABAD_DRIVE_CLEARANCE_MIN}": mag_gap >= P.ABAD_DRIVE_CLEARANCE_MIN,
        "ab/ad drum web trim never reaches the rope rim": cut == 0,
        f"swept pitch motors clear by >= {P.PITCH_MOTOR_CLEARANCE_MIN}": swept >= P.PITCH_MOTOR_CLEARANCE_MIN,
        f"ab/ad motors clear the hip end plate by >= {P.ABAD_DRIVE_CLEARANCE_MIN}": plate >= P.ABAD_DRIVE_CLEARANCE_MIN,
        "ab/ad motors do not overlap the hip block": hip_overlap < 0.01,
        "ab/ad motors clear the core and brackets": body > 0.0,
    }
    failures = [k for k, ok in checks.items() if not ok]
    for k, ok in checks.items():
        print(f"check {k}: {ok}")
    if failures:
        print("FAILED:", ", ".join(failures))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
