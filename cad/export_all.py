"""Export every printable part to STL and STEP from the parametric builders.

Usage:
    uv run python cad/export_all.py [--out stl] [--no-step]

Writes <out>/<part>.stl, <out>/step/<part>.step and <out>/manifest.csv, then
checks that every STL is a watertight mesh whose volume matches the CAD solid
and that it fits the print bed (PRINT_BED_* in cad/parameters.py, in its PRINT_UP
axis where it has one and any axis up otherwise, in-plane rotation allowed). STL/STEP files in <out> that no builder produces
any more are deleted. Exits non-zero on any failure or if the run exceeds the
spec's 180 s budget.
"""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cadquery as cq  # noqa: E402
import trimesh  # noqa: E402

from cad import (  # noqa: E402
    build_battery, build_capstan, build_carrier, build_chassis, build_ebox, build_hip, build_leg,
)
from cad import parameters as P  # noqa: E402

BUILDERS = (build_chassis, build_ebox, build_battery, build_hip, build_carrier, build_leg, build_capstan)
TIME_BUDGET_S = 180.0
VOLUME_TOL = 0.02

# Print material per part (decisions D3). A part with no entry fails the export.
MATERIAL = {
    "chassis_core_front": "PLA+",
    "chassis_core_rear": "PLA+",
    "cam_mount": "PLA+",
    "tof_mount": "PLA+",
    "ebox": "PLA+",
    "ebox_lid": "PLA+",
    "battery_cradle": "PETG",
    "hip_block_front": "PETG",
    "hip_block_rear": "PETG",
    "carrier_fl": "PETG",
    "carrier_fr": "PETG",
    "carrier_bl": "PETG",
    "carrier_br": "PETG",
    "leg_crank": "PETG",
    "leg_distal_front": "PETG",
    "leg_distal_rear_left": "PETG",
    "leg_distal_rear_right": "PETG",
    "leg_foot_cup": "TPU 95A",
    "capstan_small_drum_a": "PET-CF (100% infill)",
    "capstan_small_drum_b": "PET-CF (100% infill)",
}
# Pitch large drums: one part per corner and joint (decisions D13).
MATERIAL.update({f"capstan_drum_{c}_{j}": "PETG" for c in ("fl", "fr", "bl", "br") for j in ("a", "b")})


# How each loaded part goes on the bed, for the layer direction (review 2026-12-01, D1M-11), and the axis that
# points up in it (Neon review 2026-12-02, M27): the bed check tries only that axis for these parts, so
# fits_bed_as is the rotation on the bed in the orientation the part must print in.
LINKS = ("leg_crank", "leg_distal_front", "leg_distal_rear_left", "leg_distal_rear_right")
PRINT_ORIENTATION = {
    "chassis_core_front": "standing on its splice face (D8); supports under the four IMU standoffs",
    "chassis_core_rear": "standing on its splice face (D8)",
    "hip_block_front": "standing on its aft boss/saddle face (x = 114 mm, +X up); supports under the end plate, motor plates and housings (D16, D59)",
    "hip_block_rear": "standing on its inboard/fore boss/saddle face (x = -114 mm, -X up); supports under the end plate, motor plates and housings (D16, D59)",
    # Not settled (D55): nothing flat stands on the bed, and with Y up the ab/ad drum's ends pull across the layers.
    **{f"carrier_{c}": "not settled: held with the carriers (D47, D55); Y up is only the bed-fit check"
       for c in ("fl", "fr", "bl", "br")},
    # On its closed +Y wall, the one flat face (11 439 mm2): its +-X walls touch the bed only at the rails' ends, 36 mm
    # out, and with Z up the key's pull lifts each pad's bridge across its layers. With Y up the key's pull and the
    # ties' are both in the layers (Neon re-check 2026-12-02, dog1-hardware-3 R3-2).
    "battery_cradle": "on its closed +Y wall; supports under both rails' full length and the tie pads; the key's and the ties' pulls lie in the layers, the -Y strap ears' across them (D53)",
    **{n: "flat on a link face, layers along the link" for n in LINKS},
    **{f"capstan_drum_{c}_{j}": "flat on a face" for c in ("fl", "fr", "bl", "br") for j in ("a", "b")},
    "capstan_small_drum_a": "axis vertical",
    "capstan_small_drum_b": "axis vertical",
}
PRINT_UP = {
    "chassis_core_front": "x", "chassis_core_rear": "x",          # the splice face at x = 0
    "hip_block_front": "x", "hip_block_rear": "x",                # the end plate
    **{f"carrier_{c}": "y" for c in ("fl", "fr", "bl", "br")},    # bed fit only (D55)
    "battery_cradle": "y",                                        # the +Y wall on the bed
    **{n: "z" for n in LINKS},
    **{f"capstan_drum_{c}_{j}": "z" for c in ("fl", "fr", "bl", "br") for j in ("a", "b")},
    "capstan_small_drum_a": "z", "capstan_small_drum_b": "z",
}

# Print hold status per part (synced 1:1 with docs/assembly.md section 1; OPUS-R10-3).
# Every part must have an explicit entry: PRINTABLE (6 safe parts) or HELD (<decision IDs>: <reason>) (22 held parts).
PRINT_STATUS = {
    "cam_mount": "PRINTABLE",
    "tof_mount": "PRINTABLE",
    "ebox": "PRINTABLE",
    "ebox_lid": "PRINTABLE",
    "leg_crank": "PRINTABLE",
    "leg_foot_cup": "PRINTABLE",
    "chassis_core_front": "HELD (D59: elastic-core prying, unkeyed M4 shear-slip & x=0 splice)",
    "chassis_core_rear": "HELD (D59: elastic-core prying, unkeyed M4 shear-slip & x=0 splice)",
    "battery_cradle": "HELD (D53: 173.5 mm unfused fuse lead > 150 mm)",
    "hip_block_front": "HELD (D36/D47/D54/D59: 6801 C0, unkeyed M4 shear-slip & drive redraw)",
    "hip_block_rear": "HELD (D36/D47/D54/D59: 6801 C0, unkeyed M4 shear-slip & drive redraw)",
    **{
        f"carrier_{c}": "HELD (D36/D47/D54/D55/D56/D59: drive redraw, orientation & rope travel)"
        for c in ("fl", "fr", "bl", "br")
    },
    "leg_distal_front": "HELD (D58: knee-pin edge pressure & FSR groove bending)",
    "leg_distal_rear_left": "HELD (D58: knee-pin edge pressure & FSR groove bending)",
    "leg_distal_rear_right": "HELD (D58: knee-pin edge pressure & FSR groove bending)",
    "capstan_small_drum_a": "HELD (D36/D47/D56/D59: rope travel, motor shaft & drive redraw)",
    "capstan_small_drum_b": "HELD (D36/D47/D56/D59: rope travel, motor shaft & drive redraw)",
    **{
        f"capstan_drum_{c}_{j}": "HELD (D36/D47/D55/D59: rim-corner cap & drive redraw)"
        for c in ("fl", "fr", "bl", "br")
        for j in ("a", "b")
    },
}


def collect() -> tuple[dict[str, cq.Workplane], dict[str, int]]:
    parts: dict[str, cq.Workplane] = {}
    qty: dict[str, int] = {}
    for mod in BUILDERS:
        for name, wp in mod.parts().items():
            if name in parts:
                raise SystemExit(f"duplicate part name: {name}")
            parts[name] = wp
            qty[name] = mod.PART_QTY[name]
    return parts, qty


def fits_bed(extents, up: str | None = None) -> tuple[bool, str]:
    """Try each axis up (only `up` when given) and in-plane rotations of the bounding rectangle."""
    e = [float(v) for v in extents]
    for up in (range(3) if up is None else ("xyz".index(up),)):
        if e[up] > P.PRINT_BED_Z:
            continue
        a, b = (e[i] for i in range(3) if i != up)
        for deg in range(0, 91):
            t = math.radians(deg)
            w = a * math.cos(t) + b * math.sin(t)
            d = a * math.sin(t) + b * math.cos(t)
            if w <= P.PRINT_BED_X and d <= P.PRINT_BED_Y:
                return True, f"{'xyz'[up]}-up rot {deg} deg"
    return False, "no orientation fits"


def remove_stale(out: Path, names: set[str]) -> list[str]:
    removed = []
    for pattern, folder in (("*.stl", out), ("*.step", out / "step")):
        if not folder.is_dir():
            continue
        for f in folder.glob(pattern):
            if f.stem not in names:
                f.unlink()
                removed.append(str(f.relative_to(out)))
    return removed


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=ROOT / "stl")
    ap.add_argument("--no-step", action="store_true", help="skip STEP export")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    out: Path = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if not args.no_step:
        (out / "step").mkdir(exist_ok=True)

    parts, qty = collect()
    missing = sorted(set(parts) - set(MATERIAL))
    if missing:
        print("FAILED: no material assigned for", ", ".join(missing))
        return 1
    missing_status = sorted(set(parts) - set(PRINT_STATUS))
    if missing_status:
        print("FAILED: no print_status assigned for", ", ".join(missing_status))
        return 1
    for f in remove_stale(out, set(parts)):
        print(f"removed stale {f}")

    failures: list[str] = []
    rows = []
    total_cm3 = 0.0
    for name, wp in parts.items():
        solid = wp.val()
        if not solid.isValid():
            failures.append(f"{name}: invalid solid")
        n_solids = len(solid.Solids())
        if n_solids != 1:
            failures.append(f"{name}: {n_solids} solids, expected exactly 1 (broken boolean?)")
        n_shells = len(solid.Shells())
        if n_shells != 1:
            failures.append(f"{name}: {n_shells} shells, expected exactly 1 (sealed internal void?)")
        stl = out / f"{name}.stl"
        cq.exporters.export(
            wp, str(stl), exportType="STL",
            tolerance=P.STL_LINEAR_TOL, angularTolerance=P.STL_ANGULAR_TOL,
        )
        if not args.no_step:
            cq.exporters.export(wp, str(out / "step" / f"{name}.step"), exportType="STEP")

        mesh = trimesh.load(stl, force="mesh")
        watertight = bool(mesh.is_watertight)
        n_comps = len(mesh.split(only_watertight=False))
        if n_comps != 1:
            failures.append(f"{name}: {n_comps} STL shell components, expected exactly 1 (trapped internal void?)")
        vol = float(mesh.volume)
        cad_vol = float(solid.Volume())
        vol_ok = vol > 0 and abs(vol - cad_vol) <= VOLUME_TOL * cad_vol
        bed_ok, how = fits_bed(mesh.extents, PRINT_UP.get(name))
        if not watertight:
            failures.append(f"{name}: not watertight")
        if not vol_ok:
            failures.append(f"{name}: mesh volume {vol:.0f} vs CAD {cad_vol:.0f} mm3")
        if not bed_ok:
            failures.append(f"{name}: does not fit the bed")
        total_cm3 += qty[name] * vol / 1000.0
        ex = mesh.extents
        rows.append({
            "part": name,
            "qty": qty[name],
            "material": MATERIAL[name],
            "volume_cm3": round(vol / 1000.0, 2),
            "extents_mm": f"{ex[0]:.1f} x {ex[1]:.1f} x {ex[2]:.1f}",
            "watertight": watertight,
            "fits_bed_as": how,
            "print_orientation": PRINT_ORIENTATION.get(name, "any that fits"),
            "print_status": PRINT_STATUS[name],
        })
        print(
            f"{name:24s} qty={qty[name]:2d} {MATERIAL[name]:22s} vol={vol / 1000:7.2f} cm3 "
            f"extents={ex[0]:.1f}x{ex[1]:.1f}x{ex[2]:.1f} watertight={watertight} "
            f"vol_match={vol_ok} bed={bed_ok} ({how})"
        )

    with open(out / "manifest.csv", "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    elapsed = time.monotonic() - t0
    print(f"parts: {len(parts)} unique, {sum(qty.values())} printed; solid volume {total_cm3:.0f} cm3")
    print(f"elapsed: {elapsed:.1f} s (budget {TIME_BUDGET_S:.0f} s)")
    if elapsed > TIME_BUDGET_S:
        failures.append(f"export took {elapsed:.1f} s")
    if failures:
        print("FAILED:")
        for f in failures:
            print("  " + f)
        return 1
    print("OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
