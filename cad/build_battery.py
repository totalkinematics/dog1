"""Battery cradle on top of the e-box (decisions D18, D29).

Every dimension comes from cad/parameters.py. Body frame. The cradle is a
sleeve open at -Y: the Kobalt pack lies on its side and slides along +Y into
the Power Wheels adapter, which screws to the +X wall. The sleeve stands on two
rails along X that hold it CRADLE_RAIL_H above the e-box lid, so the Pi 4 fan
in the lid exhausts sideways through the gap. M3 screws through the rail ends
and the lid go into the e-box corner-post inserts, in place of the lid screws.
A strap through the ears at the open end retains the pack. The adapter lead
drops through a hole in the sleeve floor and the e-box lid.
"""

import math
import sys

import cadquery as cq
import numpy as np

from cad import parameters as P
from cad.build_carrier import link_poses
from cad.build_chassis import cam_mount, core_half
from cad.build_ebox import corner_post_positions, ebox, fits_bed, lid, soc_position
from cad.build_hip import _box, abad_motor, hip_block_front, hip_block_rear

TOL_MM3 = 0.01
Z_LID_TOP = P.BODY_HEIGHT / 2 + P.EBOX_HEIGHT + P.EBOX_LID_THICK
Z_BOT = P.CRADLE_Z_BOTTOM
Z_CAV0 = Z_BOT + P.CRADLE_FLOOR
Z_CEIL = Z_CAV0 + P.BATTERY_ENVELOPE_Z + P.BATTERY_FIT_CLEAR
Z_TOP = Z_CEIL + P.CRADLE_TOP_T
Z_MID = (Z_CAV0 + Z_CEIL) / 2
CX = P.BATTERY_ENVELOPE_X / 2 + P.BATTERY_FIT_CLEAR
Y0 = -(P.BATTERY_ENVELOPE_Y / 2 + P.BATTERY_FIT_CLEAR)
Y1 = -Y0
W = P.CRADLE_WALL
POSTS = corner_post_positions()
RAIL_Y = abs(POSTS[0][1])
RAIL_X = max(abs(x) for x, _y in POSTS) + P.EBOX_CORNER_POST / 2
RAIL_HW = P.CRADLE_RAIL_W / 2
RAIL_Z1 = Z_BOT + P.CRADLE_FLOOR / 2   # rails run into the sleeve floor: no coplanar faces


def _zrod(x, y, z0, z1, d) -> cq.Solid:
    return cq.Solid.makeCylinder(d / 2, z1 - z0, cq.Vector(x, y, z0), cq.Vector(0, 0, 1))


def battery_cradle() -> cq.Workplane:
    body = _box(-CX - W, CX + W, Y0, Y1 + W, Z_BOT, Z_TOP)
    for sy in (-1, 1):
        body = body.union(_box(-RAIL_X, RAIL_X, sy * RAIL_Y - RAIL_HW, sy * RAIL_Y + RAIL_HW, Z_LID_TOP, RAIL_Z1))
    for s in (-1, 1):
        body = body.union(_box(s * CX, s * (CX + W), Y0 - P.CRADLE_EAR_L, Y0, Z_CAV0, Z_CEIL))
    body = body.cut(_box(-CX, CX, Y0 - P.CRADLE_EAR_L - 1, Y1, Z_CAV0, Z_CEIL))

    # Strap slots through both ears, across the open end.
    yc = Y0 - P.CRADLE_EAR_L / 2
    for s in (-1, 1):
        body = body.cut(_box(s * (CX - 1), s * (CX + W + 1), yc - P.CRADLE_STRAP_SLOT / 2,
                             yc + P.CRADLE_STRAP_SLOT / 2, Z_MID - P.CRADLE_STRAP_W / 2,
                             Z_MID + P.CRADLE_STRAP_W / 2))
    # Adapter M3 slots in the +X wall.
    for sy in (-1, 1):
        y = sy * P.CRADLE_ADAPTER_SLOT_Y
        body = body.cut(_box(CX - 1, CX + W + 1, y - P.M3_CLEAR / 2, y + P.M3_CLEAR / 2,
                             Z_MID - P.CRADLE_ADAPTER_SLOT_L / 2, Z_MID + P.CRADLE_ADAPTER_SLOT_L / 2))
    # Tie pads for the main switch on the outside of the +X wall (D53).
    for lo, hi in key_pad_boxes():
        body = body.union(_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    for lo, hi in key_tunnel_boxes():
        body = body.cut(_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
    # M3 through the rail ends into the e-box corner posts; battery lead hole.
    for x, y in POSTS:
        body = body.cut(_zrod(x, y, Z_LID_TOP - 1, RAIL_Z1 + 1, P.M3_CLEAR))
    body = body.cut(_zrod(P.BATTERY_CABLE_HOLE_X, 0.0, Z_BOT - 1, Z_CAV0 + 1, P.BATTERY_CABLE_HOLE_D))
    return body


def key_pad_boxes() -> list[tuple[tuple, tuple]]:
    """(lo, hi) corners of each main switch tie pad, body frame; it runs 0.5 mm into the wall."""
    x0 = CX + W
    out = []
    for y, h in P.KEY_TIE_PADS:
        z = Z_BOT + h
        out.append(((x0 - 0.5, y - P.KEY_TIE_PAD_W / 2, z - P.KEY_TIE_PAD_H / 2),
                    (x0 + P.KEY_TIE_PAD_T, y + P.KEY_TIE_PAD_W / 2, z + P.KEY_TIE_PAD_H / 2)))
    return out


def key_tunnel_boxes() -> list[tuple[tuple, tuple]]:
    """(lo, hi) corners of each pad's cable tie tunnel: along Y, through the whole pad, against the wall."""
    x0 = CX + W
    out = []
    for y, h in P.KEY_TIE_PADS:
        z = Z_BOT + h
        out.append(((x0 - 0.5, y - P.KEY_TIE_PAD_W / 2 - 1, z - P.KEY_TIE_SLOT_W / 2),
                    (x0 + P.KEY_TIE_SLOT_T, y + P.KEY_TIE_PAD_W / 2 + 1, z + P.KEY_TIE_SLOT_W / 2)))
    return out


def key_envelope() -> tuple[np.ndarray, np.ndarray]:
    """Box round the pads and what is tied to them (the fixed half with the key and its loop above it,
    the fuse holder), for the clearance checks. It starts on the rails' tops: the lowest pad's lower edge is
    17 mm above them, and only the leads below it bend round the +Y rail (D53). From the sleeve's underside it
    reached 1.5 mm into that rail, a clash no check asked about (Neon re-check 2026-12-02, dog1-hardware-3 R3-5)."""
    ys = [y for y, _h in P.KEY_TIE_PADS]
    lo = np.array([CX + W, min(ys) - P.KEY_TIE_PAD_W / 2 - 2.0, RAIL_Z1])
    hi = np.array([CX + W + P.KEY_TIE_PAD_T + P.KEY_PART_T, max(ys) + P.KEY_TIE_PAD_W / 2 + 2.0, Z_BOT + P.KEY_TOP_Z])
    return lo, hi


def fuse_lead_mm() -> float:
    """Unfused positive from the adapter to the fuse holder's centre, as straight runs along the route in
    docs/wiring.md section 1: inside the cradle from the adapter down to the floor and across to the floor hole,
    down through the floor to the middle of the gap over the lid, out to the holder in front of its pads, up to the
    pads' mean height and along the wall to them (D53). The adapter's lead is taken to leave it at the middle of its
    slots on the +X wall's inner face: no maker's drawing gives where it leaves (Neon re-check 2026-12-02,
    dog1-hardware-1 F2 and dog1-hardware-2 R2-1: the sum started at the floor hole)."""
    inside = (Z_MID - Z_CAV0) + (CX - P.BATTERY_CABLE_HOLE_X)
    fuse = [(y, h) for y, h in P.KEY_TIE_PADS if y > 0]
    down = P.CRADLE_FLOOR + P.CRADLE_RAIL_H / 2
    out = CX + W + P.KEY_TIE_PAD_T + P.KEY_PART_T / 2 - P.BATTERY_CABLE_HOLE_X
    up = P.CRADLE_RAIL_H / 2 + sum(h for _y, h in fuse) / len(fuse)
    along = max(y for y, _h in fuse)
    return inside + down + out + up + along


def key_pad_checks(cradle: cq.Workplane) -> dict[str, bool]:
    """The pads stand on the wall clear of the adapter screws, each tunnel is open from end to end, and
    pad material closes it on the outside, so a tie through it holds."""
    s = cradle.val()
    x0 = CX + W
    head = P.M3_HEAD_D / 2
    on_wall = all(Y0 + 2.0 <= y - P.KEY_TIE_PAD_W / 2 and y + P.KEY_TIE_PAD_W / 2 <= Y1 - 2.0
                  and Z_BOT <= Z_BOT + h - P.KEY_TIE_PAD_H / 2 and Z_BOT + h + P.KEY_TIE_PAD_H / 2 <= Z_TOP
                  for y, h in P.KEY_TIE_PADS)
    screws = all(abs(abs(y) - P.CRADLE_ADAPTER_SLOT_Y) - P.KEY_TIE_PAD_W / 2 - head >= 3.0
                 for y, _h in P.KEY_TIE_PADS)
    open_, closed = True, True
    for y, h in P.KEY_TIE_PADS:
        z = Z_BOT + h
        xt = x0 + P.KEY_TIE_SLOT_T / 2
        for yy in np.linspace(y - P.KEY_TIE_PAD_W / 2 - 0.5, y + P.KEY_TIE_PAD_W / 2 + 0.5, 13):
            open_ &= not s.isInside(cq.Vector(xt, float(yy), z))
        xs = (x0 + P.KEY_TIE_SLOT_T + x0 + P.KEY_TIE_PAD_T) / 2
        for yy in np.linspace(y - P.KEY_TIE_PAD_W / 2 + 0.5, y + P.KEY_TIE_PAD_W / 2 - 0.5, 9):
            for zz in (z - P.KEY_TIE_SLOT_W / 2 + 0.3, z, z + P.KEY_TIE_SLOT_W / 2 - 0.3):
                closed &= s.isInside(cq.Vector(xs, float(yy), zz))
    return {
        "main switch tie pads on the +X wall": on_wall,
        "main switch tie pads clear of the adapter screw heads (>= 3 mm)": screws,
        "main switch tie tunnels open end to end": open_,
        "main switch tie tunnels closed on the outside by the pad": closed,
    }


PART_QTY = {"battery_cradle": 1}


def parts() -> dict[str, cq.Workplane]:
    return {"battery_cradle": battery_cradle()}


def box_dist(pts, lo, hi):
    out = np.maximum(np.maximum(lo - pts, pts - hi), 0.0)
    d = np.linalg.norm(out, axis=1)
    inside = np.all((pts >= lo) & (pts <= hi), axis=1)
    pen = np.minimum(pts - lo, hi - pts).min(axis=1)
    return np.where(inside, -pen, d)


def cradle_box() -> tuple[np.ndarray, np.ndarray]:
    hx = max(RAIL_X, CX + W)
    lo = np.array([-hx, min(Y0 - P.CRADLE_EAR_L, -RAIL_Y - RAIL_HW), Z_LID_TOP])
    hi = np.array([hx, max(Y1 + W, RAIL_Y + RAIL_HW), Z_TOP])
    return lo, hi


# Dowel pin lengths (bom/bom.csv, docs/assembly.md section 6, D46): pressed flush with each distal link's
# outboard face so the 6 x 20 mm elbow pins protrude 2.5 / 3.0 mm inboard and the 6 x 30 mm knee pin
# protrudes 4.5 mm inboard of DISTAL_FRONT_Y0 (122.5 mm vs 127.0 mm; CARBON-R15-4).
ELBOW_PIN_LEN = 20.0
KNEE_PIN_LEN = 30.0
ELBOW_A_PIN_Y0 = P.DISTAL_FRONT_Y0 + P.LINK_THICK - ELBOW_PIN_LEN
ELBOW_B_PIN_Y0 = P.PITCH_STACK_Y1 - ELBOW_PIN_LEN
KNEE_PIN_Y0 = P.PITCH_STACK_Y1 - KNEE_PIN_LEN


def _leg_groups(end: str) -> list:
    """Sample points of every leg part (pitch plane, relative to the hip) over
    the poses allowed at this end (D12 + D19): (name, uw, y, radius)."""
    ea, eb, k, f = link_poses(end)
    o = np.zeros_like(ea)
    t = np.linspace(0.0, 1.0, 9)[None, :, None]
    lt, hw = P.LINK_THICK, P.LINK_WIDTH / 2
    rl = math.hypot(hw, lt / 2)
    r_pin = P.LINK_PIN_D / 2.0
    groups = []
    for name, a, b, y in (("crank A", o, ea, P.CRANK_A_Y0), ("front distal link", ea, k, P.DISTAL_FRONT_Y0),
                          ("crank B", o, eb, P.CRANK_B_Y0), ("rear distal link", eb, k, P.DISTAL_REAR_Y0),
                          ("foot arm", k, f, P.DISTAL_REAR_Y0)):
        pts = (a[:, None, :] + t * (b - a)[:, None, :]).reshape(-1, 2)
        groups.append((name, pts, y + lt / 2, rl))
    groups.append(("elbow A dowel pin", ea, ELBOW_A_PIN_Y0, r_pin))
    groups.append(("elbow B dowel pin", eb, ELBOW_B_PIN_Y0, r_pin))
    groups.append(("knee dowel pin", k, KNEE_PIN_Y0, r_pin))
    groups.append(("foot ball", f, P.FOOT_CENTRE_Y, P.FOOT_BALL_DIAMETER / 2))
    return groups


def leg_clearance(box=None) -> tuple[float, str]:
    """Closest approach of links and feet to a box (the cradle's bounding box unless given), every pose
    allowed at each end (D12 + D19) x ab/ad +/-30 deg, both ends, both sides."""
    lo, hi = box if box is not None else cradle_box()
    za = P.ABAD_AXIS_Z
    best = (99.0, "none")
    for end, xh in (("front", P.BODY_LENGTH / 2), ("rear", -P.BODY_LENGTH / 2)):
        groups = _leg_groups(end)
        for side in (1, -1):
            ya = side * P.ABAD_AXIS_Y
            for a in np.linspace(-P.ABAD_RANGE_DEG, P.ABAD_RANGE_DEG, 13):
                ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
                for name, uw, y, r in groups:
                    x = xh + uw[:, 0]
                    dy = side * y - ya
                    dz = uw[:, 1]
                    y2 = ya + dy * ca - dz * sa
                    z2 = za + dy * sa + dz * ca
                    v = float((box_dist(np.stack([x, y2, z2], axis=1), lo, hi) - r).min())
                    if v < best[0]:
                        best = (v, f"{end} {'left' if side > 0 else 'right'} {name} @ abad {a:+.0f}")
    return best


def same_side_leg_gap() -> float:
    """X gap between the rearmost point of a front leg and the foremost point of
    the rear leg on the same side, link width and ball radius included (D19).
    Ab/ad turns about X, so the gap holds at every ab/ad angle."""
    f_min = min(float((uw[:, 0] - r).min()) for _n, uw, _y, r in _leg_groups("front"))
    r_max = max(float((uw[:, 0] + r).max()) for _n, uw, _y, r in _leg_groups("rear"))
    return (P.BODY_LENGTH / 2 + f_min) - (-P.BODY_LENGTH / 2 + r_max)


def _planar_pose(qa: float, qb: float):
    """Planar 5-bar forward kinematics (matching firmware/src/kinematics.cpp & sim/model.py)."""
    c, d, m = P.LEG_UPPER_LINK_C, P.LEG_LOWER_LINK_D, P.FOOT_BALL_OFFSET_M
    h = math.radians(P.zero_pose_crank_half_angle_deg())
    ea = np.array([c * math.sin(h + qa), -c * math.cos(h + qa)])
    eb = np.array([c * math.sin(-h + qb), -c * math.cos(-h + qb)])
    span = eb - ea
    dist = float(np.linalg.norm(span))
    hh = math.sqrt(max(0.0, d * d - 0.25 * dist * dist))
    mid = 0.5 * (ea + eb)
    n = np.array([-span[1], span[0]]) / dist
    k1, k2 = mid + hh * n, mid - hh * n
    k = k1 if float(np.linalg.norm(k1)) > float(np.linalg.norm(k2)) else k2
    el = (k - eb) / d
    en = np.array([-el[1], el[0]])
    phi = math.radians(P.FOOT_ANGLE_PHI)
    f = k + m * math.cos(phi) * el + m * math.sin(phi) * en
    return ea, eb, k, f


def _ik_front_left(fx: float, fy: float, fz: float):
    """Exact inverse kinematics for FL (matching firmware/src/kinematics.cpp)."""
    c, d, m = P.LEG_UPPER_LINK_C, P.LEG_LOWER_LINK_D, P.FOOT_BALL_OFFSET_M
    zh = math.radians(P.zero_pose_crank_half_angle_deg())
    phi = math.radians(P.FOOT_ANGLE_PHI)
    foot_alpha = math.atan2(m * math.sin(phi), d + m * math.cos(phi))
    foot_reach = math.sqrt(d * d + m * m + 2.0 * d * m * math.cos(phi))

    def _wrap(a: float) -> float:
        return (a + math.pi) % (2.0 * math.pi) - math.pi

    def _crank(u: float, w: float, reach: float, branch: float):
        r = math.hypot(u, w)
        if r <= 1e-3:
            return None
        cg = (c * c + r * r - reach * reach) / (2.0 * c * r)
        if not (-1.0 <= cg <= 1.0):
            return None
        return math.atan2(u, -w) + branch * math.acos(cg)

    dx = fx - 0.5 * P.BODY_LENGTH
    dy = fy - P.ABAD_AXIS_Y
    dz = fz - P.ABAD_AXIS_Z
    lat = P.FOOT_ABAD_OFFSET
    r2 = dy * dy + dz * dz - lat * lat
    if r2 <= 1.0:
        return None
    w = -math.sqrt(r2)
    abad = _wrap(math.atan2(dz, dy) - math.atan2(w, lat))
    tb = _crank(dx, w, foot_reach, -1.0)
    if tb is None:
        return None
    ebu, ebw = c * math.sin(tb), -c * math.cos(tb)
    tu, tw = dx - ebu, w - ebw
    tl = math.hypot(tu, tw)
    ca, sa = math.cos(-foot_alpha), math.sin(-foot_alpha)
    elu, elw = (ca * tu - sa * tw) / tl, (sa * tu + ca * tw) / tl
    ku, kw = ebu + elu * d, ebw + elw * d
    ta = _crank(ku, kw, d, 1.0)
    if ta is None:
        return None
    return abad, _wrap(ta - zh), _wrap(tb + zh)


def contralateral_gait_leg_gap() -> tuple[float, str]:
    """Minimum bilateral Y gap (mm) between contralateral left/right legs (FL-FR, identically BL-BR by mirror
    symmetry) across the entire Stand/Trot gait + CoM-shift cylinder (hypot(ox, oy) <= GAIT_STEP_HALF_MAX = 100 mm,
    dz in [0, GAIT_STEP_HEIGHT = 40] mm; CARBON-R7-1 / CARBON-R15-4). Uses 2 * min_inboard_y of the left leg
    (oriented link cross-sections, proud 6 x 20 / 6 x 30 mm elbow & knee dowel pins, and 40 mm foot ball), which
    is exact for opposing-phase sideways trot and conservative for shared CoM shift."""
    nx = 0.5 * P.BODY_LENGTH + P.GAIT_FOOT_NEUTRAL_OFFSET_X
    ny = P.ABAD_AXIS_Y + P.FOOT_ABAD_OFFSET
    nz = -P.STANDING_HEIGHT_NOM + P.FOOT_BALL_DIAMETER / 2.0
    lt, hw = P.LINK_THICK, P.LINK_WIDTH / 2.0
    r_pin = P.LINK_PIN_D / 2.0
    ya = P.ABAD_AXIS_Y
    t_seg = np.linspace(0.0, 1.0, 9)
    min_y, who = 1e9, "none"
    for r_frac in np.linspace(0.0, 1.0, 11):
        r_xy = float(r_frac) * P.GAIT_STEP_HALF_MAX
        n_ang = 1 if r_frac == 0.0 else 36
        for th in np.linspace(0.0, 2.0 * math.pi, n_ang, endpoint=False):
            ox, oy = r_xy * math.cos(float(th)), r_xy * math.sin(float(th))
            for dz in np.linspace(0.0, P.GAIT_STEP_HEIGHT, 9):
                res = _ik_front_left(nx + ox, ny + oy, nz + float(dz))
                if res is None:
                    continue
                abad, qa, qb = res
                if (abs(math.degrees(abad)) > P.ABAD_RANGE_DEG
                        or not P.joint_pose_allowed(math.degrees(qa), math.degrees(qb), "front")):
                    continue
                ea, eb, k, f = _planar_pose(qa, qb)
                ca, sa = math.cos(abad), math.sin(abad)
                y_ext = (lt / 2.0) * abs(ca) + hw * abs(sa)
                for name, p0, p1, yc in (
                    ("crank A", np.zeros(2), ea, P.CRANK_A_Y0 + lt / 2.0),
                    ("front distal link", ea, k, P.DISTAL_FRONT_Y0 + lt / 2.0),
                    ("crank B", np.zeros(2), eb, P.CRANK_B_Y0 + lt / 2.0),
                    ("rear distal link", eb, k, P.DISTAL_REAR_Y0 + lt / 2.0),
                    ("foot arm", k, f, P.DISTAL_REAR_Y0 + lt / 2.0),
                ):
                    ws = p0[1] + t_seg * (p1[1] - p0[1])
                    y_in = float((ya + (yc - ya) * ca - ws * sa - y_ext).min())
                    if y_in < min_y:
                        min_y = y_in
                        who = f"{name} @ abad {math.degrees(abad):+.1f} deg (ox={ox:+.0f}, oy={oy:+.0f}, dz={dz:.0f})"
                for name, pt, y_lo in (
                    ("elbow A dowel pin", ea, ELBOW_A_PIN_Y0),
                    ("elbow B dowel pin", eb, ELBOW_B_PIN_Y0),
                    ("knee dowel pin", k, KNEE_PIN_Y0),
                ):
                    y_pin = ya + (y_lo - ya) * ca - float(pt[1]) * sa - r_pin * abs(sa)
                    if y_pin < min_y:
                        min_y = y_pin
                        who = f"{name} @ abad {math.degrees(abad):+.1f} deg (ox={ox:+.0f}, oy={oy:+.0f}, dz={dz:.0f})"
                y_foot = ya + (P.FOOT_CENTRE_Y - ya) * ca - float(f[1]) * sa - P.FOOT_BALL_DIAMETER / 2.0
                if y_foot < min_y:
                    min_y = y_foot
                    who = f"foot ball @ abad {math.degrees(abad):+.1f} deg (ox={ox:+.0f}, oy={oy:+.0f}, dz={dz:.0f})"
    return 2.0 * min_y, who


def contralateral_joint_mode_midline_clearance() -> dict[str, float]:
    """Quantify single-leg sagittal midline (y = 0) clearance across all per-leg firmware-allowed Joint-mode poses
    (D12 + D19 x ab/ad in [-30, 0] deg, including proud 6 x 20 / 6 x 30 mm dowel pins; CARBON-R7-1 / CARBON-R15-4).
    Negative min_y means simultaneous contralateral inward adduction (FL+FR or BL+BR in Joint slider mode) collides
    across y = 0."""
    lt, hw = P.LINK_THICK, P.LINK_WIDTH / 2.0
    r_pin = P.LINK_PIN_D / 2.0
    ya = P.ABAD_AXIS_Y
    groups = _leg_groups("front")
    ea0, eb0, k0, f0 = _planar_pose(0.0, 0.0)
    t_seg = np.linspace(0.0, 1.0, 9)
    zero_segs = (
        ("crank A", np.zeros(2), ea0, P.CRANK_A_Y0 + lt / 2.0),
        ("front distal link", ea0, k0, P.DISTAL_FRONT_Y0 + lt / 2.0),
        ("crank B", np.zeros(2), eb0, P.CRANK_B_Y0 + lt / 2.0),
        ("rear distal link", eb0, k0, P.DISTAL_REAR_Y0 + lt / 2.0),
        ("foot arm", k0, f0, P.DISTAL_REAR_Y0 + lt / 2.0),
    )
    zero_pins = (
        ("elbow A dowel pin", ea0, ELBOW_A_PIN_Y0),
        ("elbow B dowel pin", eb0, ELBOW_B_PIN_Y0),
        ("knee dowel pin", k0, KNEE_PIN_Y0),
    )

    def _min_y_zero(abad_deg: float) -> float:
        a = math.radians(abad_deg)
        ca, sa = math.cos(a), math.sin(a)
        y_ext = (lt / 2.0) * abs(ca) + hw * abs(sa)
        best = ya + (P.FOOT_CENTRE_Y - ya) * ca - float(f0[1]) * sa - P.FOOT_BALL_DIAMETER / 2.0
        for _n, p0, p1, yc in zero_segs:
            ws = p0[1] + t_seg * (p1[1] - p0[1])
            best = min(best, float((ya + (yc - ya) * ca - ws * sa - y_ext).min()))
        for _n, pt, y_lo in zero_pins:
            best = min(best, ya + (y_lo - ya) * ca - float(pt[1]) * sa - r_pin * abs(sa))
        return best

    def _min_y_all(abad_deg: float) -> float:
        a = math.radians(abad_deg)
        ca, sa = math.cos(a), math.sin(a)
        y_ext_link = (lt / 2.0) * abs(ca) + hw * abs(sa)
        best = 1e9
        for name, uw, yc, r in groups:
            if name == "foot ball":
                y_ext = r
            elif "dowel pin" in name:
                y_ext = r * abs(sa)
            else:
                y_ext = y_ext_link
            best = min(best, float((ya + (yc - ya) * ca - uw[:, 1] * sa - y_ext).min()))
        return best

    def _bisect_zero_crossing(fn) -> float:
        lo, hi = -P.ABAD_RANGE_DEG, 0.0
        for _ in range(30):
            mid = 0.5 * (lo + hi)
            if fn(mid) < 0.0:
                lo = mid
            else:
                hi = mid
        return hi

    return {
        "zero_pitch_abad_neg30_min_y_mm": _min_y_zero(-P.ABAD_RANGE_DEG),
        "all_allowed_abad_neg30_min_y_mm": _min_y_all(-P.ABAD_RANGE_DEG),
        "max_safe_inward_abad_zero_pitch_deg": _bisect_zero_crossing(_min_y_zero),
        "max_safe_inward_abad_all_allowed_deg": _bisect_zero_crossing(_min_y_all),
    }


def standing_stride() -> dict[str, tuple[float, float, bool]]:
    """Foot x range (relative to the hip) at the nominal standing depth per end,
    and whether +/-GAIT_STEP_HALF_MAX about the gait neutral point fits (D19)."""
    depth = P.STANDING_HEIGHT_NOM - P.LEG_PIVOT_OFFSET_H - P.FOOT_BALL_DIAMETER / 2
    out = {}
    for end, sgn in (("front", 1.0), ("rear", -1.0)):
        _ea, _eb, _k, f = link_poses(end)
        u = f[np.abs(f[:, 1] + depth) < 5.0, 0]
        c = sgn * P.GAIT_FOOT_NEUTRAL_OFFSET_X
        fits = bool(u.size) and u.min() <= c - P.GAIT_STEP_HALF_MAX and u.max() >= c + P.GAIT_STEP_HALF_MAX
        out[end] = (float(u.min()), float(u.max()), fits)
    return out


def torso_lowest_z() -> float:
    """Lowest point of the parts fixed to the torso (body frame, mm)."""
    solids = [core_half(front=True).val(), core_half(front=False).val(), hip_block_front().val(),
              hip_block_rear().val(), abad_motor(1), abad_motor(-1)]
    return min(s.BoundingBox().zmin for s in solids)


def design_checks(cradle: cq.Workplane) -> dict[str, bool]:
    s = cradle.val()
    bb = s.BoundingBox()
    fx, fy = soc_position()
    hole_r = P.BATTERY_CABLE_HOLE_D / 2
    checks = {
        "rails stand on the e-box lid": abs(Z_BOT - P.CRADLE_RAIL_H - Z_LID_TOP) < 1e-9
        and abs(bb.zmin - Z_LID_TOP) < 1e-6,
        "top matches CRADLE_Z_TOP": abs(Z_TOP - P.CRADLE_Z_TOP) < 1e-9,
        "air gap over the lid >= 10 mm": P.CRADLE_RAIL_H >= 10.0,
        "Pi 4 fan between the rails": abs(fy) + P.FAN_SIZE / 2 <= RAIL_Y - RAIL_HW,
        "rails within the e-box footprint": RAIL_X <= P.EBOX_LENGTH / 2 and RAIL_Y + RAIL_HW <= P.EBOX_WIDTH / 2,
        "rail screws over the corner posts": all(abs(x) + P.M3_CLEAR / 2 <= RAIL_X for x, _y in POSTS),
        "battery lead hole over the cavity and between the rails":
            P.BATTERY_CABLE_HOLE_X + hole_r <= CX and hole_r <= RAIL_Y - RAIL_HW,
        "battery lead hole clear of the fan opening (>= 3 mm)":
            math.hypot(P.BATTERY_CABLE_HOLE_X - fx, fy) - hole_r - P.FAN_OPENING_D / 2 >= 3.0,
        "adapter slots inside the +X wall": P.CRADLE_ADAPTER_SLOT_Y + P.M3_CLEAR / 2 <= Y1 - 2.0
            and Z_MID - P.CRADLE_ADAPTER_SLOT_L / 2 >= Z_CAV0 + 2.0,
        "cradle behind the camera lens (>= 20 mm)": bb.xmax <= P.CAM_MOUNT_X - 20.0,
        f"lowest torso part at nominal height >= {P.TORSO_GROUND_CLEARANCE_MIN:.0f} mm":
            P.STANDING_HEIGHT_NOM + torso_lowest_z() >= P.TORSO_GROUND_CLEARANCE_MIN,
    }
    ebox_z = cq.Vector(0, 0, P.BODY_HEIGHT / 2)
    lid_z = cq.Vector(0, 0, P.BODY_HEIGHT / 2 + P.EBOX_HEIGHT)
    for name, other in (("front core half", core_half(front=True).val()), ("rear core half", core_half(front=False).val()),
                        ("e-box", ebox().val().translate(ebox_z)), ("e-box lid", lid().val().translate(lid_z)),
                        ("camera bracket", cam_mount().val()),
                        ("front hip block", hip_block_front().val()), ("rear hip block", hip_block_rear().val()),
                        ("front left ab/ad motor", abad_motor(1)), ("front right ab/ad motor", abad_motor(-1)),
                        ("rear left ab/ad motor", abad_motor(1).mirror("YZ")),
                        ("rear right ab/ad motor", abad_motor(-1).mirror("YZ"))):
        checks[f"clear of the {name}"] = s.intersect(other).Volume() < TOL_MM3
    clear, _who = leg_clearance()
    checks[f"legs and feet clear by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm over the workspace"] = (
        clear >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    key_clear, _who = leg_clearance(key_envelope())
    checks[f"main switch and fuse clear of the legs by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm over the workspace"] = (
        key_clear >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    klo, khi = key_envelope()
    key_box = _box(klo[0], khi[0], klo[1], khi[1], klo[2], khi[2]).val()
    for name, other in (("camera bracket", cam_mount().val()), ("front hip block", hip_block_front().val()),
                        ("front core half", core_half(front=True).val())):
        checks[f"main switch and fuse clear of the {name}"] = key_box.intersect(other).Volume() < TOL_MM3
    rails = [_box(-RAIL_X, RAIL_X, sy * RAIL_Y - RAIL_HW, sy * RAIL_Y + RAIL_HW, Z_LID_TOP, RAIL_Z1).val() for sy in (1, -1)]
    checks["main switch and fuse clear of the cradle's rails"] = all(key_box.intersect(r).Volume() < TOL_MM3 for r in rails)
    checks["what is tied to the pads stays above the rails"] = min(h for _y, h in P.KEY_TIE_PADS) - P.KEY_TIE_PAD_H / 2 >= RAIL_Z1 - Z_BOT
    checks.update(key_pad_checks(cradle))
    checks[f"same-side front and rear legs clear by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm in x"] = (
        same_side_leg_gap() >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    contra_gap, _contra_who = contralateral_gait_leg_gap()
    checks[f"contralateral left/right legs clear by >= {P.CRADLE_LEG_CLEARANCE_MIN} mm across Stand/Trot gait workspace"] = (
        contra_gap >= P.CRADLE_LEG_CLEARANCE_MIN
    )
    for end, (_lo, _hi, fits) in standing_stride().items():
        checks[f"{end} legs reach +/-{P.GAIT_STEP_HALF_MAX:.0f} mm about the gait neutral point"] = fits
    return checks


if __name__ == "__main__":
    failures = []
    cradle = battery_cradle()
    s = cradle.val()
    bb = s.BoundingBox()
    if not (s.isValid() and len(s.Solids()) == 1 and s.Volume() > 0 and fits_bed(bb)):
        failures.append(f"battery_cradle (solids={len(s.Solids())})")
    print(f"battery_cradle: valid={s.isValid()} solids={len(s.Solids())} vol={s.Volume():.0f} mm3 "
          f"bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} x=[{bb.xmin:.1f},{bb.xmax:.1f}] "
          f"y=[{bb.ymin:.1f},{bb.ymax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] bed={fits_bed(bb)} qty=1")
    clear, who = leg_clearance()
    print(f"lowest torso part at nominal height: {P.STANDING_HEIGHT_NOM + torso_lowest_z():.1f} mm "
          f"(min {P.TORSO_GROUND_CLEARANCE_MIN:.0f}); leg workspace clearance to the cradle: {clear:+.1f} mm ({who})")
    print(f"same-side front/rear leg x gap: {same_side_leg_gap():+.1f} mm")
    contra_gap, contra_who = contralateral_gait_leg_gap()
    mid_clr = contralateral_joint_mode_midline_clearance()
    print(f"contralateral left/right leg y gap across Stand/Trot gait workspace: {contra_gap:+.1f} mm ({contra_who}); "
          f"Joint-mode midline crossing past abad {mid_clr['max_safe_inward_abad_all_allowed_deg']:+.1f} deg "
          f"({mid_clr['max_safe_inward_abad_zero_pitch_deg']:+.1f} deg at zero pitch)")
    for end, (lo, hi, _fits) in standing_stride().items():
        c = (1 if end == "front" else -1) * P.GAIT_FOOT_NEUTRAL_OFFSET_X
        print(f"{end} foot x at standing depth: {lo:+.0f}..{hi:+.0f} mm; gait needs "
              f"{c - P.GAIT_STEP_HALF_MAX:+.0f}..{c + P.GAIT_STEP_HALF_MAX:+.0f}")
    for check, ok in design_checks(cradle).items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
