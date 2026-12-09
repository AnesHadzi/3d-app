"""A scan project copied from the scanner: profiles/stepKKK.ply, plus calib.json, turntable.json and angles."""
import json
import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from scanapp.plyio import read_ply

SOURCE_COMMENT = "source 0=cam0 1=cam1 2=both"   # firmware marks profiles with these source codes
STEP_RE = re.compile(r"^step(\d{3,})\.ply$")   # 3 digits from the scanner; more above 999


class ProjectError(Exception):
    pass


@dataclass
class Rig:
    centers: np.ndarray        # (2, 3) camera centers in the rig frame (= cam0 camera frame), mm
    T_tt_from_rig: np.ndarray  # (4, 4) rig frame -> turntable frame at θ = 0


@dataclass
class Stop:
    step: int
    theta_deg: float
    xyz: np.ndarray     # (N, 3) float64, rig frame, mm
    weight: np.ndarray  # (N,) float64
    source: np.ndarray  # (N,) uint8: 0 = cam0 only, 1 = cam1 only, 2 = both cameras
    dropped: int = 0    # points with a non-finite coordinate or weight, left out


def _read_json(path: Path) -> dict:
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError) as e:
        raise ProjectError(f"cannot read {path}: {e}") from e


def load_rig(calib_path: Path, turntable_path: Path | None) -> Rig:
    c = _read_json(calib_path)
    try:
        R = np.array(c["stereo"]["R"], float).reshape(3, 3)
        T = np.array(c["stereo"]["T"], float).reshape(3)
    except (KeyError, ValueError) as e:
        raise ProjectError(f"{calib_path}: no valid stereo R and T ({e})") from e
    centers = np.stack([np.zeros(3), -R.T @ T])   # X_cam1 = R X_cam0 + T  ->  cam1 center = -Rᵀ T
    if turntable_path is None:
        return Rig(centers, np.eye(4))
    t = _read_json(turntable_path)
    try:
        M = np.array(t["T_rig_from_tt"], float).reshape(4, 4)
    except (KeyError, ValueError) as e:
        raise ProjectError(f"{turntable_path}: no valid T_rig_from_tt ({e})") from e
    Rm = M[:3, :3]
    if not (np.allclose(Rm @ Rm.T, np.eye(3), atol=1e-6) and abs(np.linalg.det(Rm) - 1) < 1e-6
            and np.allclose(M[3], [0, 0, 0, 1])):
        raise ProjectError(f"{turntable_path}: T_rig_from_tt is not a rigid transform")
    return Rig(centers, np.linalg.inv(M))


def load_angles(path: Path) -> dict[int, float]:
    a = _read_json(path)
    try:
        angles = {int(k): float(v) for k, v in a["theta_deg"].items()}
    except (KeyError, ValueError, AttributeError, TypeError) as e:
        raise ProjectError(f"{path}: expected {{\"theta_deg\": {{\"<step>\": <deg>}}}} ({e})") from e
    bad = [k for k, v in angles.items() if not np.isfinite(v)]
    if bad:
        raise ProjectError(f"{path}: angle is not a finite number for step(s) {bad}")
    return angles


def load_stops(project_dir: Path, angles: dict[int, float] | None = None,
               step_deg: float | None = None) -> list[Stop]:
    """Stops sorted by step. θ comes from angles, else step * step_deg; a single stop may have neither (θ = 0)."""
    prof = Path(project_dir) / "profiles"
    files = sorted((p for p in prof.glob("step*.ply") if STEP_RE.match(p.name)), key=lambda p: int(STEP_RE.match(p.name).group(1))) if prof.is_dir() else []
    if not files:
        raise ProjectError(f"no profiles/stepKKK.ply in {project_dir}")
    if angles is None and step_deg is None and len(files) > 1:
        raise ProjectError(f"{len(files)} stops but no angles: add angles.json or give --step-deg "
                           "(--step-deg 0 if all stops are at the same angle)")
    stops = []
    for f in files:
        k = int(STEP_RE.match(f.name).group(1))
        if angles is not None:
            if k not in angles:
                raise ProjectError(f"no angle for step {k} in the angles file")
            theta = angles[k]
        else:
            theta = k * step_deg if step_deg is not None else 0.0
        try:
            v, comments = read_ply(f)
            xyz = np.stack([v["x"], v["y"], v["z"]], axis=1).astype(np.float64)
            weight, source = v["weight"].astype(np.float64), v["source"].astype(np.uint8)
        except (KeyError, ValueError) as e:
            raise ProjectError(f"{f}: {e}") from e
        if SOURCE_COMMENT not in comments:
            raise ProjectError(f"{f}: written before the firmware told cam0-only from cam1-only points "
                               f"(no 'comment {SOURCE_COMMENT}'); run `scanner profile` on the scanner again")
        if len(source) and source.max() > 2:
            raise ProjectError(f"{f}: unknown point source {int(source.max())} (expected 0, 1 or 2)")
        ok = np.isfinite(xyz).all(axis=1) & np.isfinite(weight)
        stops.append(Stop(k, theta, xyz[ok], weight[ok], source[ok], int((~ok).sum())))
    return stops
