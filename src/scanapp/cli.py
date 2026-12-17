"""scanapp fuse | simulate"""
import argparse
import sys
from pathlib import Path

import numpy as np

from scanapp import sim
from scanapp.fuse import FuseOptions, fuse_project, fuse_scan
from scanapp.project import ProjectError


def _std(v: str) -> float | None:
    return None if v == "none" else float(v)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="scanapp", description="PC processing for the 3D scanner")
    sub = ap.add_subparsers(dest="cmd", required=True)

    f = sub.add_parser("fuse", help="fuse a project's profiles into a mesh")
    f.add_argument("project", type=Path, help="project folder copied from the scanner (has profiles/)")
    f.add_argument("--out", type=Path, help="output folder (default <project>/fused)")
    f.add_argument("--calib", type=Path, help="calib.json (default <project>/calib.json)")
    f.add_argument("--turntable", type=Path, help="turntable.json (default <project>/turntable.json if present)")
    g = f.add_mutually_exclusive_group()
    g.add_argument("--angles", type=Path, help="angles.json (default <project>/angles.json if present)")
    g.add_argument("--step-deg", type=float, help="θ = step number × this, instead of an angles file")
    d = FuseOptions()
    f.add_argument("--voxel", type=float, default=d.voxel_mm, help="voxel size, mm (default %(default)s)")
    f.add_argument("--trunc", type=float, default=d.trunc_mm, help="truncation, mm (default %(default)s)")
    f.add_argument("--min-hits", type=float, default=d.min_hits, help="default %(default)s")
    f.add_argument("--max-std", type=_std, default=d.max_std_mm, help="mm, or 'none' (default %(default)s)")
    f.add_argument("--formats", default=",".join(d.formats), help="mesh formats (default %(default)s)")

    c = sub.add_parser("fuse-scan", help="mesh from a continuous scan (scan.ply + poses.csv from the scanner)")
    c.add_argument("scan", type=Path, help="folder with scan.ply and poses.csv")
    c.add_argument("--calib", type=Path, required=True, help="calib.json from the scanner")
    c.add_argument("--out", type=Path, help="output folder (default <scan>/fused)")
    c.add_argument("--z-min", type=float, help="leave out points lower than this, mm (the turntable surface)")
    c.add_argument("--max-radius", type=float, help="leave out points farther from the axis than this, mm")
    c.add_argument("--voxel", type=float, default=d.voxel_mm, help="voxel size, mm (default %(default)s)")
    c.add_argument("--trunc", type=float, default=d.trunc_mm, help="truncation, mm (default %(default)s)")
    c.add_argument("--min-hits", type=float, default=d.min_hits, help="default %(default)s")
    c.add_argument("--max-std", type=_std, default=d.max_std_mm, help="mm, or 'none' (default %(default)s)")
    c.add_argument("--formats", default=",".join(d.formats), help="mesh formats (default %(default)s)")

    s = sub.add_parser("simulate", help="write a synthetic project (no hardware needed)")
    s.add_argument("out", type=Path)
    s.add_argument("--shape", choices=["sphere", "box"], default="sphere")
    s.add_argument("--step-deg", type=float, default=1.0)
    s.add_argument("--noise", type=float, default=0.03, help="point noise along the view ray, mm")
    a = ap.parse_args(argv)

    try:
        if a.cmd == "simulate":
            shape = sim.sphere([8, 0, 25], 20) if a.shape == "sphere" else sim.box([5, 3, 20], [15, 10, 15])
            sim.write_project(a.out, shape, np.arange(0, 360, a.step_deg), np.arange(5.0, 45.0, 0.25), a.noise)
            print(f"wrote {a.out}")
            return 0
        if a.cmd == "fuse-scan":
            opts = FuseOptions(a.voxel, a.trunc, a.min_hits, a.max_std, d.min_triangles,
                               tuple(x for x in a.formats.split(",") if x))
            r = fuse_scan(a.scan, a.out or a.scan / "fused", a.calib, opts, a.z_min, a.max_radius)
            print(f"{r['points']} points -> {r['mesh']['triangles']} triangles; files: {', '.join(r['files'])}")
            return 0
        p = a.project
        turntable = a.turntable or (p / "turntable.json" if (p / "turntable.json").exists() else None)
        angles = a.angles or (p / "angles.json" if a.step_deg is None and (p / "angles.json").exists() else None)
        opts = FuseOptions(a.voxel, a.trunc, a.min_hits, a.max_std, d.min_triangles,
                           tuple(x for x in a.formats.split(",") if x))
        r = fuse_project(p, a.out or p / "fused", a.calib or p / "calib.json", turntable, angles, a.step_deg, opts)
    except (ProjectError, ValueError, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print(f"{r['stops']} stops, {r['points']} points -> {r['mesh']['triangles']} triangles; "
          f"files: {', '.join(r['files'])}")
    for w in r["warnings"]:
        print(f"warning: {w}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
