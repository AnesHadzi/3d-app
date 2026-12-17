"""A continuous scan from the scanner: scan.ply (points already in the turntable frame) + poses.csv + calib.json.

The points need no placement. TSDF needs the camera each point was seen from, in the same frame. The scanner moves
the disc, so in the disc's frame the cameras move: for every frame, camera = P⁻¹ · (axis ← rig) · center, with
P = (Rx,y(tilt) · Rz(theta), shift) the frame's pose against the calibrated axis (firmware: rigid.cpp axis_pose).
"""
import csv
import json
import warnings
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from scanapp.plyio import read_ply
from scanapp.project import ProjectError


def load_axis_cameras(calib: Path) -> np.ndarray:
    """(2, 3) camera centers in the calibrated turntable-axis frame (z = axis), from calib.json."""
    c = json.loads(Path(calib).read_text())
    try:
        R = np.array(c["stereo"]["R"], float).reshape(3, 3)
        T = np.array(c["stereo"]["T"], float).reshape(3)
        Ra = np.array(c["turntable"]["axis_R"], float).reshape(3, 3)   # rig <- axis
        ta = np.array(c["turntable"]["axis_t"], float).reshape(3)
    except (KeyError, ValueError) as e:
        raise ProjectError(f"{calib}: needs stereo R and T and the turntable axis ({e})") from e
    rig = np.stack([np.zeros(3), -R.T @ T])
    return (rig - ta) @ Ra   # Raᵀ (C - ta), row-wise


def frame_cameras(poses: Path, axis_cams: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(frames, valid, cams): cams[f] = (2, 3) camera centers in the disc's frame for frame f (NaN if no pose)."""
    with open(poses, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ProjectError(f"{poses}: no rows")
    col = lambda k: np.array([float(r[k]) for r in rows])
    frame = np.array([int(r["frame"]) for r in rows])
    valid = col("valid") > 0
    tilt = np.stack([col("tilt_x_deg"), col("tilt_y_deg"), np.zeros(len(rows))], axis=1)
    R = Rotation.from_rotvec(np.radians(tilt)) * Rotation.from_rotvec(
        np.radians(np.stack([np.zeros(len(rows)), np.zeros(len(rows)), col("theta_deg")], axis=1)))
    shift = np.stack([col("shift_x_mm"), col("shift_y_mm"), col("shift_z_mm")], axis=1)
    cams = np.stack([R.inv().apply(axis_cams[c] - shift) for c in (0, 1)], axis=1)   # Rᵀ (C - shift)
    cams[~valid] = np.nan
    return frame, cams


def load_cloud(scan_dir: Path, calib: Path):
    """-> xyz (N,3), weight (N,), source (N,), origins (N,3): the camera of each point, in the disc's frame."""
    d = Path(scan_dir)
    v, _ = read_ply(d / "scan.ply")
    xyz = np.stack([v["x"], v["y"], v["z"]], axis=1).astype(np.float64)
    weight, source, fr = v["weight"].astype(np.float64), v["source"].astype(np.uint8), v["frame"].astype(np.int64)
    frames, cams = frame_cameras(d / "poses.csv", load_axis_cameras(calib))
    at = {int(f): i for i, f in enumerate(frames)}
    idx = np.array([at.get(int(f), -1) for f in np.unique(fr)])
    lut = np.full(int(fr.max()) + 1, -1, np.int64)
    lut[np.unique(fr)] = idx
    row = lut[fr]
    lost = row < 0   # the scanner can stop before it has written the last pose rows: those points have no camera
    if lost.any():
        warnings.warn(f"{int(lost.sum())} point(s) of {len(np.unique(fr[lost]))} frame(s) have no row in poses.csv and are left out")
    c = cams[np.maximum(row, 0)]                                                  # (N, 2, 3)
    table = np.stack([c[:, 0], c[:, 1], c.mean(axis=1)], axis=1)   # cam0, cam1, midpoint for both
    origins = table[np.arange(len(xyz)), source]
    ok = ~lost & np.isfinite(xyz).all(axis=1) & np.isfinite(origins).all(axis=1) & np.isfinite(weight)
    return xyz[ok], weight[ok], source[ok], origins[ok]
