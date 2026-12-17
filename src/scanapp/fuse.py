"""The whole PC pipeline for one project: load, place (D2), fuse (D3, D4), mesh (D5), check (D6), write."""
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from scanapp import checks, mesh
from scanapp.placement import place
from scanapp.plyio import write_vertices
from scanapp.project import ProjectError, load_angles, load_rig, load_stops
from scanapp.tsdf import SparseTSDF, filter_voxels


@dataclass
class FuseOptions:
    voxel_mm: float = 0.25          # about the spacing between neighboring points; smaller leaves holes
    trunc_mm: float = 1.0
    min_hits: float = 1.0           # D4: voxels crossed by fewer points are dropped
    max_std_mm: float | None = 0.5  # D4: voxels whose distances disagree more are dropped; None = keep
    min_triangles: int = 100        # mesh parts smaller than this are dropped
    formats: tuple[str, ...] = ("stl", "ply", "obj")


MESH_FORMATS = ("stl", "ply", "obj")
OUTPUTS = ["raw.ply", "points.ply", "report.json"] + [f"mesh.{f}" for f in MESH_FORMATS]


def fuse_project(project_dir: Path, out_dir: Path, calib: Path, turntable: Path | None = None,
                 angles: Path | None = None, step_deg: float | None = None,
                 opts: FuseOptions = FuseOptions()) -> dict:
    """Writes raw.ply, mesh.<fmt>, points.ply and report.json into out_dir and returns the report."""
    bad = [f for f in opts.formats if f not in MESH_FORMATS]
    if bad or not opts.formats:
        raise ValueError(f"mesh formats must be some of {', '.join(MESH_FORMATS)}; got {list(opts.formats)}")
    rig = load_rig(calib, turntable)
    stops = load_stops(project_dir, load_angles(angles) if angles else None, step_deg)
    if turntable is None and any(s.theta_deg != 0 for s in stops):
        raise ProjectError("stops at different angles need turntable.json (the turntable axis)")
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    for name in OUTPUTS:   # no stale files from an earlier run that could look current
        (out / name).unlink(missing_ok=True)

    tsdf = SparseTSDF(opts.voxel_mm, opts.trunc_mm)
    placed = []
    for s in stops:
        P, O = place(rig, s)
        tsdf.integrate(P, O, s.weight)
        placed.append(P)
    raw = np.concatenate(placed)
    write_vertices(out / "raw.ply", {
        "x": raw[:, 0].astype(np.float32), "y": raw[:, 1].astype(np.float32), "z": raw[:, 2].astype(np.float32),
        "weight": np.concatenate([s.weight for s in stops]).astype(np.float32),
        "step": np.concatenate([np.full(len(s.xyz), s.step, np.int32) for s in stops])})

    vox = filter_voxels(tsdf.voxels(), opts.min_hits, opts.max_std_mm)
    V, F = mesh.extract(vox, opts.voxel_mm)
    m = mesh.clean(V, F, opts.min_triangles)
    V, N = np.asarray(m.vertices), np.asarray(m.vertex_normals)
    warnings = []
    files = ["raw.ply"]
    if len(m.triangles):
        files += [p.name for p in mesh.save(m, out, list(opts.formats))]
        hits = checks.vertex_hits(V, vox, opts.voxel_mm)
        write_vertices(out / "points.ply", {
            "x": V[:, 0].astype(np.float32), "y": V[:, 1].astype(np.float32), "z": V[:, 2].astype(np.float32),
            "nx": N[:, 0].astype(np.float32), "ny": N[:, 1].astype(np.float32), "nz": N[:, 2].astype(np.float32),
            "hits": hits.astype(np.float32)})
        files.append("points.ply")
    elif len(raw) == 0:
        hits = np.zeros(0)
        warnings.append("no points in any profile (was the laser on?)")
    else:
        hits = np.zeros(0)
        warnings.append("no surface: the stops are too far apart for the voxel size. "
                        "Use more stops or a larger --voxel; raw.ply has the placed points.")
    dropped = sum(s.dropped for s in stops)
    if dropped:
        warnings.append(f"{dropped} point(s) with non-finite values were left out")

    # n counts only points within trunc of the mesh; a stop whose n is far below points is mostly off the surface
    per_stop = [{"step": s.step, "theta_deg": s.theta_deg, "points": int(len(P)),
                 **checks.stop_residual(V, N, P, opts.trunc_mm)}
                for s, P in zip(stops, placed)]
    rms = [r["rms_mm"] for r in per_stop if r["n"] >= 20]
    limit = 3 * float(np.median(rms)) if rms else None
    flagged = [r["step"] for r in per_stop
               if limit is not None and r["n"] >= 20 and abs(r["mean_mm"]) > limit]
    if flagged:
        warnings.append(f"{len(flagged)} stop(s) sit off the fused surface; their angle may be wrong: {flagged}")
    report = {
        "version": 1, "options": asdict(opts), "files": files, "warnings": warnings,
        "stops": len(stops), "points": int(len(raw)), "dropped_points": dropped, "voxels": int(len(vox.D)),
        "mesh": {"vertices": int(len(V)), "triangles": int(len(m.triangles))},
        "coverage": {"low_hits_fraction": float(np.mean(hits < 3)) if len(hits) else None,
                     "median_hits": float(np.median(hits)) if len(hits) else None},
        "stop_check": {"limit_mm": limit, "flagged": flagged, "per_stop": per_stop},
    }
    (out / "report.json").write_text(json.dumps(report, indent=1))
    return report


def fuse_scan(scan_dir: Path, out_dir: Path, calib: Path, opts: FuseOptions = FuseOptions(),
              z_min: float | None = None, max_radius: float | None = None) -> dict:
    """A continuous scan (scan.ply + poses.csv, points already in the turntable frame) -> mesh, as fuse_project does.
    z_min / max_radius leave out the turntable itself (points lower than z_min, or farther than max_radius from the axis)."""
    from scanapp.cloud import load_cloud
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    xyz, weight, source, origins = load_cloud(scan_dir, calib)
    keep = np.ones(len(xyz), bool)
    if z_min is not None:
        keep &= xyz[:, 2] >= z_min
    if max_radius is not None:
        keep &= np.hypot(xyz[:, 0], xyz[:, 1]) <= max_radius
    xyz, weight, source, origins = xyz[keep], weight[keep], source[keep], origins[keep]
    tsdf = SparseTSDF(opts.voxel_mm, opts.trunc_mm)
    tsdf.integrate(xyz, origins, weight)
    vox = filter_voxels(tsdf.voxels(), opts.min_hits, opts.max_std_mm)
    V, F = mesh.extract(vox, opts.voxel_mm)
    m = mesh.clean(V, F, opts.min_triangles)
    files = [p.name for p in mesh.save(m, out, list(opts.formats))] if len(m.triangles) else []
    report = {"options": asdict(opts), "z_min": z_min, "max_radius": max_radius, "points": int(len(xyz)),
              "voxels": int(len(vox.D)), "mesh": {"vertices": int(len(m.vertices)), "triangles": int(len(m.triangles))},
              "files": files}
    (out / "report.json").write_text(json.dumps(report, indent=1))
    return report
