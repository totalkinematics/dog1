"""Chassis core halves, camera and ToF brackets, IMU standoffs (decisions D8).

Every dimension comes from cad/parameters.py. Body frame throughout: origin on
the torso reference plane at the body centre, +X forward, +Y left, +Z up.
The core is split at x = 0 into two halves that print standing on their
splice face and bolt together with M4 through-bolts. The top e-box
(cad/build_ebox.py) and the camera bracket screw into heat-set inserts in the
inward lips along the top of the side walls. The ToF bracket and the hip
blocks bolt to the end walls.
"""

import math
import sys

import cadquery as cq

from cad import parameters as P
from cad.build_ebox import fits_bed

HALF_L = P.CHASSIS_CORE_LENGTH / 2
HALF_W = P.CHASSIS_CORE_WIDTH / 2
INNER_Y = HALF_W - P.CHASSIS_WALL
Z_TOP = P.BODY_HEIGHT / 2
Z_BOT = -P.BODY_HEIGHT / 2
SPLICE_T = P.CHASSIS_SPLIT_FLANGE / 2
CAVITY_X1 = HALF_L - P.CHASSIS_END_WALL


def _box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _rod(x, y, z, d, h, axis) -> cq.Solid:
    return cq.Solid.makeCylinder(d / 2, h, cq.Vector(x, y, z), cq.Vector(*axis))


def core_half(front: bool) -> cq.Workplane:
    body = _box(0, HALF_L, -HALF_W, HALF_W, Z_BOT, Z_TOP)
    body = body.cut(_box(SPLICE_T, CAVITY_X1, -INNER_Y, INNER_Y, Z_BOT + P.CHASSIS_FLOOR, Z_TOP + 1))
    for s in (-1, 1):
        y0, y1 = sorted((s * INNER_Y, s * (INNER_Y - P.CHASSIS_LIP_W)))
        body = body.union(_box(SPLICE_T, CAVITY_X1, y0, y1, Z_TOP - P.CHASSIS_LIP_THICK, Z_TOP))

    # Splice wall: harness opening and 6x M4 through-bolts.
    ow, oh = P.CHASSIS_SPLICE_OPENING_W / 2, P.CHASSIS_SPLICE_OPENING_H / 2
    body = body.cut(_box(-1, SPLICE_T + 1, -ow, ow, -oh, oh))
    for sy in (-1, 1):
        for z in P.CHASSIS_SPLICE_BOLT_Z:
            body = body.cut(_rod(-1, sy * P.CHASSIS_SPLICE_BOLT_Y, z, P.M4_CLEAR, SPLICE_T + 2, (1, 0, 0)))

    # End wall: 4x M4 for the hip block.
    for sy in (-1, 1):
        for sz in (-1, 1):
            body = body.cut(_rod(CAVITY_X1 - 1, sy * P.HIP_BLOCK_BOLT_Y, sz * P.HIP_BLOCK_BOLT_Z,
                                 P.M4_CLEAR, P.CHASSIS_END_WALL + 2, (1, 0, 0)))

    # Floor & side walls: 8x M4 x 20 for the aft-extended hip block saddle & cheek flanges (OPUS-R4-4).
    for bx in P.HIP_SADDLE_BOLT_X:
        for sy in (-1, 1):
            body = body.cut(_rod(bx, sy * P.HIP_BLOCK_BOLT_Y, Z_BOT - 1,
                                 P.M4_CLEAR, P.CHASSIS_FLOOR + 2, (0, 0, 1)))
            body = body.cut(_rod(bx, sy * (INNER_Y - 1), P.HIP_SADDLE_SIDE_BOLT_Z,
                                 P.M4_CLEAR, P.CHASSIS_WALL + 2, (0, sy, 0)))


    # Lip inserts for the e-box.
    for sy in (-1, 1):
        body = body.cut(_rod(P.EBOX_MOUNT_X, sy * P.EBOX_MOUNT_Y, Z_TOP - P.M3_INSERT_DEPTH,
                             P.M3_INSERT_D, P.M3_INSERT_DEPTH + 1, (0, 0, 1)))

    # Side-wall leg harness pass-throughs (both sides, mirrored to rear half too): 45 deg pitched roof in +X
    # so the core half prints x-up standing on its splice face with zero supports (Audit 2026-12-07, DOG1-CAD-BOM-DOCS-8).
    hx0 = P.CHASSIS_HARNESS_HOLE_X - P.CHASSIS_HARNESS_HOLE_H / 2
    hx1 = P.CHASSIS_HARNESS_HOLE_X + P.CHASSIS_HARNESS_HOLE_H / 2
    hz0 = P.CHASSIS_HARNESS_HOLE_Z - P.CHASSIS_HARNESS_HOLE_W / 2
    hz1 = P.CHASSIS_HARNESS_HOLE_Z + P.CHASSIS_HARNESS_HOLE_W / 2
    hpeak = hx1 + P.CHASSIS_HARNESS_HOLE_W / 2
    harness_pts = [(hx0, hz0), (hx1, hz0), (hpeak, P.CHASSIS_HARNESS_HOLE_Z), (hx1, hz1), (hx0, hz1)]
    harness_cut = cq.Workplane("XZ").polyline(harness_pts).close().extrude(2 * HALF_W + 4.0, both=True)
    body = body.cut(harness_cut)

    if front:
        # Lip inserts for the camera bracket.
        for bx in P.CAM_BRACKET_BOLT_X:
            for sy in (-1, 1):
                body = body.cut(_rod(bx, sy * P.CAM_BRACKET_BOLT_Y, Z_TOP - P.M3_INSERT_DEPTH,
                                     P.M3_INSERT_D, P.M3_INSERT_DEPTH + 1, (0, 0, 1)))
        # End wall inserts for the ToF bracket and ToF cable pass-through slot inside the hip-block notch.
        for sy in (-1, 1):
            body = body.cut(_rod(HALF_L - P.M3_INSERT_DEPTH, sy * P.TOF_BRACKET_BOLT_Y, P.TOF_MOUNT_Z,
                                 P.M3_INSERT_D, P.M3_INSERT_DEPTH + 1, (1, 0, 0)))
        body = body.cut(_box(CAVITY_X1 - 1, HALF_L + 1, -P.TOF_CABLE_SLOT_W / 2, P.TOF_CABLE_SLOT_W / 2,
                             P.TOF_CABLE_SLOT_Z - P.TOF_CABLE_SLOT_H / 2, P.TOF_CABLE_SLOT_Z + P.TOF_CABLE_SLOT_H / 2))
        # IMU standoffs with M3 inserts on the floor.
        z0 = Z_BOT + P.CHASSIS_FLOOR
        d = P.IMU_HOLE_SPACING / 2
        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = P.IMU_MOUNT_X + sx * d, P.IMU_MOUNT_Y + sy * d
                body = body.union(_rod(x, y, z0 - 0.5, P.IMU_STANDOFF_D, P.IMU_STANDOFF_H + 0.5, (0, 0, 1)))
                body = body.cut(_rod(x, y, z0 + P.IMU_STANDOFF_H - P.M3_INSERT_DEPTH,
                                     P.M3_INSERT_D, P.M3_INSERT_DEPTH + 1, (0, 0, 1)))
        return body
    return body.mirror("YZ")


def _optical_axis(pitch_deg: float) -> tuple[float, float, float]:
    p = math.radians(pitch_deg)
    return (math.cos(p), 0.0, math.sin(p))


def _plate(point, pitch_deg, setback, size, t, holes, hole_d):
    """Sensor plate whose front face centre sits `setback` behind `point` on the axis."""
    ax = _optical_axis(pitch_deg)
    fc = tuple(point[i] - setback * ax[i] for i in range(3))
    plate = _box(-t, 0, -size / 2, size / 2, -size / 2, size / 2)
    for y, z in holes:
        plate = plate.cut(_rod(-t - 1, y, z, hole_d, t + 2, (1, 0, 0)))
    plate = plate.rotate((0, 0, 0), (0, 1, 0), -pitch_deg).translate(fc)
    return plate, fc


def _midplane_x(fc, t, pitch_deg, z_world) -> float:
    """World x of the plate mid-plane at height z_world, in the y = 0 section."""
    th = math.radians(-pitch_deg)
    z_l = (z_world - fc[2] - (t / 2) * math.sin(th)) / math.cos(th)
    return fc[0] - (t / 2) * math.cos(th) + z_l * math.sin(th)


def camera_plate():
    hx, hz = P.CAM_HOLE_SPACING_X / 2, P.CAM_HOLE_SPACING_Y / 2
    holes = [(sy * hx, -P.CAM_LENS_OFFSET_Z + sz * hz) for sy in (-1, 1) for sz in (-1, 1)]
    return _plate((P.CAM_MOUNT_X, P.CAM_MOUNT_Y, P.CAM_MOUNT_Z), P.CAM_PITCH_DEG, P.CAM_PLATE_SETBACK,
                  P.CAM_PLATE_SIZE, P.CAM_PLATE_T, holes, P.CAM_HOLE_D)


def tof_plate():
    d = P.TOF_HOLE_SPACING / 2
    holes = [(sy * d, sz * d) for sy in (-1, 1) for sz in (-1, 1)]
    return _plate((P.TOF_MOUNT_X, P.TOF_MOUNT_Y, P.TOF_MOUNT_Z), P.TOF_PITCH_DEG, P.TOF_PLATE_SETBACK,
                  P.TOF_PLATE_SIZE, P.TOF_PLATE_T, holes, P.TOF_HOLE_D)


def cam_mount() -> cq.Workplane:
    plate, fc = camera_plate()
    z0, z1 = Z_TOP, Z_TOP + P.CAM_BRACKET_BASE_T
    base = _box(P.CAM_BRACKET_X0, HALF_L, -HALF_W, HALF_W, z0, z1)
    for bx in P.CAM_BRACKET_BOLT_X:
        for sy in (-1, 1):
            base = base.cut(_rod(bx, sy * P.CAM_BRACKET_BOLT_Y, z0 - 1, P.M3_CLEAR,
                                 P.CAM_BRACKET_BASE_T + 2, (0, 0, 1)))
    neck_x1 = _midplane_x(fc, P.CAM_PLATE_T, P.CAM_PITCH_DEG, (z0 + z1) / 2)
    nw = P.CAM_BRACKET_NECK_W / 2
    neck = _box(P.CAM_BRACKET_X0, neck_x1, -nw, nw, z0, z1)
    return base.union(neck).union(plate)


def tof_mount() -> cq.Workplane:
    plate, fc = tof_plate()
    x0, x1 = HALF_L, HALF_L + P.TOF_BRACKET_FLANGE_T
    fw, fh, fz = P.TOF_BRACKET_FLANGE_W / 2, P.TOF_BRACKET_FLANGE_H / 2, P.TOF_MOUNT_Z
    flange = _box(x0, x1, -fw, fw, fz - fh, fz + fh)
    for sy in (-1, 1):
        flange = flange.cut(_rod(x0 - 1, sy * P.TOF_BRACKET_BOLT_Y, fz, P.M3_CLEAR,
                                 P.TOF_BRACKET_FLANGE_T + 2, (1, 0, 0)))
    # Matching ToF cable pass-through slot below the arm, aligned with the front core end wall slot.
    flange = flange.cut(_box(x0 - 1, x1 + 1, -P.TOF_CABLE_SLOT_W / 2, P.TOF_CABLE_SLOT_W / 2,
                             P.TOF_CABLE_SLOT_Z - P.TOF_CABLE_SLOT_H / 2, P.TOF_CABLE_SLOT_Z + P.TOF_CABLE_SLOT_H / 2))
    arm_x1 = _midplane_x(fc, P.TOF_PLATE_T, P.TOF_PITCH_DEG, fc[2])
    aw, ah = P.TOF_BRACKET_ARM_W / 2, P.TOF_BRACKET_ARM_H / 2
    arm = _box(x1 - 1, arm_x1, -aw, aw, fc[2] - ah, fc[2] + ah)
    return flange.union(arm).union(plate)


PART_QTY = {"chassis_core_front": 1, "chassis_core_rear": 1, "cam_mount": 1, "tof_mount": 1}


def parts() -> dict[str, cq.Workplane]:
    return {
        "chassis_core_front": core_half(front=True),
        "chassis_core_rear": core_half(front=False),
        "cam_mount": cam_mount(),
        "tof_mount": tof_mount(),
    }


def tof_ground_hits_mm() -> tuple[float, float]:
    """Ground distance ahead of the sensor for the beam centre and the FOV lower edge."""
    h = P.STANDING_HEIGHT_NOM + P.TOF_MOUNT_Z
    centre = h / math.tan(math.radians(-P.TOF_PITCH_DEG))
    lower = h / math.tan(math.radians(-P.TOF_PITCH_DEG + P.TOF_FOV_DEG / 2))
    return centre, lower


def chassis_splice_bolt_metrics() -> dict[str, float]:
    """Rigid-flange overturning-moment tension, unkeyed vertical + 1-leg roll-torsion shear, and friction-slip
    audit of the 6x M4 x 20 central chassis splice at x = 0 (y = +/-40 mm, z = (-40, 0, +40) mm; NEON-R9-1 /
    NEON-R10-2). Evaluates both 1-leg (including eccentric roll torsion M_x = F_z * FOOT_CENTRE_Y across the
    bolt-group polar moment J_p = 16,000 mm^2) and symmetric 2-leg 160 N & self-consistent 259.6 N foot landing
    loads at gait-neutral x = 230 mm and full forward stride x = 330 mm across both top-edge (z = +55 mm) and
    top-lip-centroid (z = +51 mm) compression pivot assumptions, plus DIN 125 M4 polymer washer bearing over
    M4_CLEAR = 4.5 mm."""
    z_bolts = P.CHASSIS_SPLICE_BOLT_Z
    y_bolt = P.CHASSIS_SPLICE_BOLT_Y
    z_bot_abs = abs(min(z_bolts))
    jp = 2.0 * sum(y_bolt * y_bolt + zb * zb for zb in z_bolts)
    y_foot = P.FOOT_CENTRE_Y
    z_outer = P.BODY_HEIGHT / 2.0
    z_lip = P.BODY_HEIGHT / 2.0 - P.CHASSIS_LIP_THICK / 2.0
    f_pre_min = P.M4_SEAT_TORQUE_MIN_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    f_pre_max = P.M4_SEAT_TORQUE_MAX_NM * 1000.0 / (P.M4_NUT_FACTOR_K * 4.0)
    d_inner = max(P.M4_WASHER_ID, P.M4_CLEAR)
    a_wash = math.pi / 4.0 * (P.M4_WASHER_D ** 2 - d_inner ** 2)

    out: dict[str, float] = {
        "n_bolts": float(2 * len(z_bolts)),
        "bolt_group_jp_mm2": jp,
        "foot_roll_arm_y_mm": y_foot,
        "bolt_preload_min_n": f_pre_min,
        "bolt_preload_max_n": f_pre_max,
        "bolt_washer_area_mm2": a_wash,
        "bolt_washer_stress_max_mpa": f_pre_max / a_wash,
        "pivot_outer_z_mm": z_outer,
        "pivot_lip_z_mm": z_lip,
    }
    for piv_tag, z_piv in (("outer", z_outer), ("lip", z_lip)):
        ds = [z_piv - zb for zb in z_bolts]
        sum_d2 = 2.0 * sum(d * d for d in ds)
        d_max = max(ds)
        out[f"sum_d2_{piv_tag}_mm2"] = sum_d2
        for n_legs in (1, 2):
            for fz_tag, fz in (("160n", 160.0), ("260n", 259.6)):
                v_tot = n_legs * fz
                v_per_bolt = v_tot / (2.0 * len(z_bolts))
                # Eccentric 1-leg landing / diagonal-trot stance applies roll torsion M_x = F_z * FOOT_CENTRE_Y
                # across x = 0; on the loaded-side bottom corner bolt (y = +/-40, z = -40), torsional shear
                # V_tor_y = M_x * |z_bot| / J_p, V_tor_z = M_x * y_bolt / J_p adds directly to V_z_direct (NEON-R10-2).
                mx = fz * y_foot if n_legs == 1 else 0.0
                v_tor_y = mx * z_bot_abs / jp
                v_tor_z = mx * y_bolt / jp
                v_corner_bolt = math.hypot(v_tor_y, v_per_bolt + v_tor_z)
                out[f"moment_x_{n_legs}leg_{fz_tag}_nmm"] = mx
                out[f"shear_total_{n_legs}leg_{fz_tag}_n"] = v_tot
                out[f"shear_per_bolt_{n_legs}leg_{fz_tag}_n"] = v_per_bolt
                out[f"shear_corner_bolt_{n_legs}leg_{fz_tag}_n"] = v_corner_bolt
                out[f"mu_req_global_{n_legs}leg_{fz_tag}_min_preload"] = v_tot / (6.0 * f_pre_min)
                out[f"mu_req_global_{n_legs}leg_{fz_tag}_max_preload"] = v_tot / (6.0 * f_pre_max)
                for x_foot in (230.0, 330.0):
                    my = n_legs * fz * x_foot
                    f_bot = my * d_max / sum_d2
                    sfx = f"{n_legs}leg_{fz_tag}_x{int(x_foot)}_{piv_tag}"
                    out[f"moment_y_{n_legs}leg_{fz_tag}_x{int(x_foot)}_nmm"] = my
                    out[f"bot_tension_{sfx}_n"] = f_bot
                    out[f"bot_preload_sf_min_{sfx}"] = f_pre_min / f_bot
                    out[f"bot_preload_sf_max_{sfx}"] = f_pre_max / f_bot
                    out[f"mu_req_bot_bolt_{sfx}_min_preload"] = (
                        v_corner_bolt / (f_pre_min - f_bot) if f_pre_min > f_bot else math.inf
                    )
                    out[f"mu_req_bot_bolt_{sfx}_max_preload"] = (
                        v_corner_bolt / (f_pre_max - f_bot) if f_pre_max > f_bot else math.inf
                    )
    out["governing_1leg_roll_moment_x_nmm"] = out["moment_x_1leg_260n_nmm"]
    out["governing_1leg_corner_shear_n"] = out["shear_corner_bolt_1leg_260n_n"]
    out["governing_1leg_mu_req_min_preload"] = max(
        out["mu_req_bot_bolt_1leg_260n_x330_outer_min_preload"],
        out["mu_req_bot_bolt_1leg_260n_x330_lip_min_preload"],
    )
    out["governing_1leg_mu_req_max_preload"] = max(
        out["mu_req_bot_bolt_1leg_260n_x330_outer_max_preload"],
        out["mu_req_bot_bolt_1leg_260n_x330_lip_max_preload"],
    )
    out["governing_2leg_tension_n"] = max(
        out["bot_tension_2leg_260n_x330_outer_n"],
        out["bot_tension_2leg_260n_x330_lip_n"],
    )
    out["governing_2leg_mu_req_min_preload"] = max(
        out["mu_req_global_2leg_260n_min_preload"],
        out["mu_req_bot_bolt_2leg_260n_x330_outer_min_preload"],
        out["mu_req_bot_bolt_2leg_260n_x330_lip_min_preload"],
    )
    return out


def chassis_splice_bolt_gate_passes(
    m: dict[str, float] | None = None,
    mu_max: float = 0.25,
) -> bool:
    """Strict structural gate for the unkeyed 6x M4 x 20 central chassis splice at x = 0 (NEON-R9-1 / NEON-R10-2):
    requires F_pre_min >= 1.25 * F_splice_2leg (both outer-edge z = +55 mm and lip-centroid z = +51 mm pivots
    under 2-leg 259.6 N @ x = 330 mm landing) AND unkeyed friction mu_req <= mu_max (0.25) at F_pre_min across
    BOTH 2-leg vertical shear AND 1-leg eccentric diagonal-trot roll torsion (M_x = F_z * FOOT_CENTRE_Y)."""
    sm = chassis_splice_bolt_metrics() if m is None else m
    f_pre_min = sm["bolt_preload_min_n"]
    return (
        f_pre_min >= 1.25 * sm["bot_tension_2leg_260n_x330_outer_n"]
        and f_pre_min >= 1.25 * sm["bot_tension_2leg_260n_x330_lip_n"]
        and sm["mu_req_global_2leg_260n_min_preload"] <= mu_max
        and sm["mu_req_bot_bolt_2leg_260n_x330_outer_min_preload"] <= mu_max
        and sm["mu_req_bot_bolt_2leg_260n_x330_lip_min_preload"] <= mu_max
        and sm["mu_req_bot_bolt_1leg_260n_x330_outer_min_preload"] <= mu_max
        and sm["mu_req_bot_bolt_1leg_260n_x330_lip_min_preload"] <= mu_max
        and sm["mu_req_bot_bolt_1leg_160n_x330_lip_min_preload"] <= mu_max
    )


def design_checks() -> dict[str, bool]:
    cam_p, cam_fc = camera_plate()
    tof_p, tof_fc = tof_plate()
    cam_bb, tof_bb = cam_p.val().BoundingBox(), tof_p.val().BoundingBox()

    def faces_axis(plate, fc, pitch):
        ax = _optical_axis(pitch)
        s = plate.val()
        behind = cq.Vector(*(fc[i] - 0.5 * ax[i] for i in range(3)))
        ahead = cq.Vector(*(fc[i] + 0.5 * ax[i] for i in range(3)))
        return s.isInside(behind) and not s.isInside(ahead)

    lip_lo, lip_hi = INNER_Y - P.CHASSIS_LIP_W, INNER_Y

    def in_lip(y):
        return lip_lo + 1 <= y - P.M3_INSERT_D / 2 and y + P.M3_INSERT_D / 2 <= lip_hi - 1

    nut = P.M4_NUT_AF / 2
    m4_w = P.M4_WASHER_D / 2
    end_nut_x = CAVITY_X1 - P.M4_WASHER_T - P.M4_NYLOCK_H
    centre_hit, low_hit = tof_ground_hits_mm()
    return {
        "camera plate faces along its optical axis": faces_axis(cam_p, cam_fc, P.CAM_PITCH_DEG),
        "ToF plate faces along its axis": faces_axis(tof_p, tof_fc, P.TOF_PITCH_DEG),
        "camera plate clears ToF plate by >= 2 mm": cam_bb.zmin - tof_bb.zmax >= 2.0,
        "camera bracket clears e-box by >= 5 mm": P.CAM_BRACKET_X0 - P.EBOX_LENGTH / 2 >= 5.0,
        "IMU board clears splice wall by >= 2 mm": P.IMU_MOUNT_X - P.IMU_BOARD_W / 2 - SPLICE_T >= 2.0,
        "IMU board inside cavity": P.IMU_MOUNT_X + P.IMU_BOARD_W / 2 <= CAVITY_X1
        and P.IMU_BOARD_H / 2 <= INNER_Y,
        "e-box inserts inside lips": in_lip(P.EBOX_MOUNT_Y),
        "camera inserts inside lips": in_lip(P.CAM_BRACKET_BOLT_Y),
        "splice nuts clear opening and side walls": P.CHASSIS_SPLICE_BOLT_Y - nut >= P.CHASSIS_SPLICE_OPENING_W / 2 + 2
        and P.CHASSIS_SPLICE_BOLT_Y + nut <= INNER_Y,
        "splice and hip nuts below lips": max(max(P.CHASSIS_SPLICE_BOLT_Z), P.HIP_BLOCK_BOLT_Z) + nut
        <= Z_TOP - P.CHASSIS_LIP_THICK,
        "hip nuts clear side walls": P.HIP_BLOCK_BOLT_Y + nut <= INNER_Y,
        "ToF bolt heads clear the arm": P.TOF_BRACKET_BOLT_Y - P.M3_NUT_AF / 2 >= P.TOF_BRACKET_ARM_W / 2 + 1,
        "hip bolts clear ToF flange": P.HIP_BLOCK_BOLT_Y - nut >= P.TOF_BRACKET_FLANGE_W / 2 + 1,
        "ToF beam centre meets ground 0.7-1.2 m ahead": 700.0 <= centre_hit <= 1200.0,
        "ToF FOV lower edge meets ground >= 0.4 m ahead": low_hit >= 400.0,
        "ToF cable slot inside ToF flange and below arm": (
            P.TOF_CABLE_SLOT_Z - P.TOF_CABLE_SLOT_H / 2 >= P.TOF_MOUNT_Z - P.TOF_BRACKET_FLANGE_H / 2 + 2.0
            and P.TOF_CABLE_SLOT_Z + P.TOF_CABLE_SLOT_H / 2 <= tof_fc[2] - P.TOF_BRACKET_ARM_H / 2 - 1.5
            and P.TOF_CABLE_SLOT_W / 2 <= P.TOF_BRACKET_BOLT_Y - P.M3_NUT_AF / 2 - 1.5
        ),
        "side-wall leg harness cutouts below top lips and clear of end walls": (
            P.CHASSIS_HARNESS_HOLE_Z + P.CHASSIS_HARNESS_HOLE_W / 2 <= Z_TOP - P.CHASSIS_LIP_THICK - 5.0
            and P.CHASSIS_HARNESS_HOLE_X + P.CHASSIS_HARNESS_HOLE_H / 2 + P.CHASSIS_HARNESS_HOLE_W / 2 <= CAVITY_X1 - 5.0
            and P.CHASSIS_HARNESS_HOLE_X - P.CHASSIS_HARNESS_HOLE_H / 2 >= SPLICE_T + 10.0
        ),
        "hip saddle floor M4 washers/nuts clear cavity walls, IMU and end-wall nuts": (
            P.HIP_BLOCK_BOLT_Y + m4_w <= INNER_Y - 1.0
            and max(P.HIP_SADDLE_BOLT_X) + m4_w <= end_nut_x - 0.5
            and min(P.HIP_SADDLE_BOLT_X) - m4_w >= P.IMU_MOUNT_X + P.IMU_BOARD_W / 2 + 10.0
        ),
        "hip saddle side-wall M4 washers/nuts clear floor, harness cutouts and end-wall nuts": (
            P.HIP_SADDLE_SIDE_BOLT_Z - m4_w >= Z_BOT + P.CHASSIS_FLOOR + 2.0
            and P.HIP_SADDLE_SIDE_BOLT_Z + m4_w <= P.CHASSIS_HARNESS_HOLE_Z - P.CHASSIS_HARNESS_HOLE_W / 2 - 5.0
            and max(P.HIP_SADDLE_BOLT_X) + m4_w <= end_nut_x - 0.5
        ),
    }


if __name__ == "__main__":
    failures = []
    for name, wp in parts().items():
        s = wp.val()
        bb = s.BoundingBox()
        ok = s.isValid() and s.Volume() > 0 and fits_bed(bb)
        if not ok:
            failures.append(name)
        print(
            f"{name}: valid={s.isValid()} vol={s.Volume():.0f} mm3 bbox={bb.xlen:.1f}x{bb.ylen:.1f}x{bb.zlen:.1f} "
            f"x=[{bb.xmin:.1f},{bb.xmax:.1f}] z=[{bb.zmin:.1f},{bb.zmax:.1f}] bed={fits_bed(bb)} qty={PART_QTY[name]}"
        )
    centre_hit, low_hit = tof_ground_hits_mm()
    print(f"IMU board centre: ({P.IMU_MOUNT_X:.1f}, {P.IMU_MOUNT_Y:.1f}, {P.IMU_MOUNT_Z:.1f})")
    print(f"ToF ground hits: centre {centre_hit:.0f} mm, FOV lower edge {low_hit:.0f} mm")
    sm = chassis_splice_bolt_metrics()
    print(
        f"x=0 central splice 6x M4 x 20 audit (D59-HELD; F_pre={sm['bolt_preload_min_n']:.0f}-{sm['bolt_preload_max_n']:.0f} N, "
        f"DIN 125 washer over 4.5 mm hole={sm['bolt_washer_stress_max_mpa']:.2f} MPa <= 20 MPa): "
        f"1-leg 259.6N@x330 bot_T={sm['bot_tension_1leg_260n_x330_outer_n']:.1f}/{sm['bot_tension_1leg_260n_x330_lip_n']:.1f} N "
        f"+ roll torsion M_x={sm['governing_1leg_roll_moment_x_nmm'] / 1000.0:.2f} N*m -> corner V={sm['governing_1leg_corner_shear_n']:.1f} N/bolt "
        f"(mu_req={sm['mu_req_bot_bolt_1leg_260n_x330_outer_min_preload']:.2f}/{sm['mu_req_bot_bolt_1leg_260n_x330_lip_min_preload']:.2f} @625N, "
        f"{sm['mu_req_bot_bolt_1leg_260n_x330_outer_max_preload']:.2f}/{sm['mu_req_bot_bolt_1leg_260n_x330_lip_max_preload']:.2f} @875N > 0.25 slip!); "
        f"2-leg 259.6N@x330 bot_T={sm['bot_tension_2leg_260n_x330_outer_n']:.1f}/{sm['bot_tension_2leg_260n_x330_lip_n']:.1f} N "
        f"(SF={sm['bot_preload_sf_min_2leg_260n_x330_outer']:.2f}/{sm['bot_preload_sf_min_2leg_260n_x330_lip']:.2f} < 1.0 separation!), "
        f"V_tot={sm['shear_total_2leg_260n_n']:.1f} N unkeyed shear (bot mu_req=inf @625N, "
        f"{sm['mu_req_bot_bolt_2leg_260n_x330_outer_max_preload']:.2f}/{sm['mu_req_bot_bolt_2leg_260n_x330_lip_max_preload']:.2f} @875N; "
        f"held pending D59 redraw shear keys + lower splice bolt upgrade)"
    )
    for check, ok in design_checks().items():
        print(f"check {check}: {ok}")
        if not ok:
            failures.append(check)
    if failures:
        print("FAILED:", ", ".join(failures))
        sys.exit(1)
