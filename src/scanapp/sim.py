"""Synthetic scans in the scanner's own file format, for tests and demos (no hardware needed).

Turntable frame: z up along the axis, origin on the axis at the top plane. The laser sheet is the plane
y = 0 and shines along +x. The cameras sit 239 mm from the axis, ±30° either side of the laser,
at 50 mm height, looking at the axis: like the rig in docs/design.md.
"""
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np

from scanapp.placement import apply, rot_z
from scanapp.plyio import write_vertices
from scanapp.project import SOURCE_COMMENT

Sdf = Callable[[np.ndarray], np.ndarray]   # (N, 3) object-frame points -> signed distance, mm


def sphere(center, r: float) -> Sdf:
    c = np.asarray(center, float)
    return lambda X: np.linalg.norm(X - c, axis=1) - r


def box(center, half) -> Sdf:
    c, h = np.asarray(center, float), np.asarray(half, float)

    def f(X):
        q = np.abs(X - c) - h
        return np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(axis=1), 0)
    return f


def _look_at(center: np.ndarray, target: np.ndarray) -> np.ndarray:
    """4x4 turntable -> camera (OpenCV axes: z forward, y down)."""
    z = target - center
    z /= np.linalg.norm(z)
    x = np.cross(z, [0.0, 0.0, -1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    M = np.eye(4)
    M[:3, :3] = np.stack([x, y, z])
    M[:3, 3] = -M[:3, :3] @ center
    return M


@dataclass
class SimRig:
    cam_from_tt: tuple[np.ndarray, np.ndarray]   # 4x4 turntable -> cam0, cam1

    @staticmethod
    def default(distance: float = 239.0, half_angle_deg: float = 30.0, height: float = 50.0) -> "SimRig":
        a = np.radians(half_angle_deg)
        target = np.array([0.0, 0.0, height])
        cams = tuple(_look_at(np.array([-distance * np.cos(a), s * distance * np.sin(a), height]), target)
                     for s in (-1.0, 1.0))
        return SimRig(cams)

    def centers_tt(self) -> np.ndarray:
        return np.stack([-M[:3, :3].T @ M[:3, 3] for M in self.cam_from_tt])

    def calib_json(self) -> dict:
        """The parts of the scanner's calib.json the PC tool reads (stereo R, T), plus plausible rest."""
        M0, M1 = self.cam_from_tt
        rel = M1 @ np.linalg.inv(M0)   # X_cam1 = R X_cam0 + T
        K = [1800.0, 0, 728, 0, 1800.0, 544, 0, 0, 1]
        cam = {"K": K, "dist": [0, 0, 0, 0, 0], "size": [1456, 1088], "rms": 0.1}
        return {"version": 1, "created": "sim", "software_version": "sim", "cam0": cam, "cam1": cam,
                "stereo": {"R": rel[:3, :3].ravel().tolist(), "T": rel[:3, 3].tolist(), "rms": 0.1,
                           "baseline_mm": float(np.linalg.norm(rel[:3, 3])), "axis_angle_deg": 60.0},
                "laser_plane": None}


def _march(f: Sdf, P: np.ndarray, d: np.ndarray, t_max: np.ndarray, iters: int = 400) -> np.ndarray:
    """Sphere tracing from P along unit directions d. Distance to the first hit, inf if none before t_max."""
    t = np.zeros(len(P))
    live = np.ones(len(P), bool)
    hit = np.zeros(len(P), bool)
    for _ in range(iters):
        if not live.any():
            break
        idx = np.flatnonzero(live)
        s = f(P[idx] + t[idx, None] * d[idx])
        done = s < 1e-5
        hit[idx[done]] = True
        live[idx[done]] = False
        t[idx[~done]] += np.maximum(s[~done], 1e-4)
        live &= t < t_max
    t[~hit] = np.inf
    return t


def _normal(f: Sdf, X: np.ndarray, h: float = 1e-4) -> np.ndarray:
    g = np.stack([f(X + h * e) - f(X - h * e) for e in np.eye(3)], axis=1)
    return g / np.linalg.norm(g, axis=1, keepdims=True)


def profile(f: Sdf, rig: SimRig, theta_deg: float, z_rows: np.ndarray, noise_mm: float,
            rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """One stop: the object turned by θ, the laser sheet y = 0. Returns rig-frame points, weights, sources."""
    R = rot_z(theta_deg)
    Rinv = rot_z(-theta_deg)
    g = lambda X: f(apply(Rinv, X))   # the object at this stop, in the turntable frame
    P = np.stack([np.full_like(z_rows, -150.0), np.zeros_like(z_rows), z_rows], axis=1)
    d = np.tile([1.0, 0.0, 0.0], (len(P), 1))
    t = _march(g, P, d, np.full(len(P), 300.0))
    X = P[np.isfinite(t)] + t[np.isfinite(t), None] * d[np.isfinite(t)]
    n = _normal(g, X)
    seen = []
    for c in rig.centers_tt():
        to_c = c - X
        dist = np.linalg.norm(to_c, axis=1)
        to_c /= dist[:, None]
        front = np.sum(n * to_c, axis=1) > 0.05
        free = ~np.isfinite(_march(g, X + 0.05 * n, to_c, dist - 0.1))
        seen.append(front & free)
    s0, s1 = seen
    src = np.where(s0 & s1, 2, np.where(s0, 0, 1)).astype(np.uint8)
    keep = s0 | s1
    X, src = X[keep], src[keep]
    origins = np.stack([rig.centers_tt()[0], rig.centers_tt()[1], rig.centers_tt().mean(axis=0)])[src]
    view = origins - X
    view /= np.linalg.norm(view, axis=1, keepdims=True)
    X = X + rng.normal(0.0, noise_mm, len(X))[:, None] * view
    w = np.where(src == 2, 1.0, 1.0 / 1.96)
    return apply(rig.cam_from_tt[0], X), w, src


def write_project(out: Path, f: Sdf, thetas_deg: np.ndarray, z_rows: np.ndarray, noise_mm: float = 0.0,
                  seed: int = 0, rig: SimRig | None = None) -> Path:
    """A project like the scanner writes it, plus calib.json, turntable.json and angles.json."""
    rig = rig or SimRig.default()
    rng = np.random.default_rng(seed)
    out = Path(out)
    (out / "profiles").mkdir(parents=True, exist_ok=True)
    for k, th in enumerate(thetas_deg):
        X, w, src = profile(f, rig, float(th), z_rows, noise_mm, rng)
        write_vertices(out / "profiles" / f"step{k:03d}.ply",
                       {"x": X[:, 0].astype(np.float32), "y": X[:, 1].astype(np.float32),
                        "z": X[:, 2].astype(np.float32), "weight": w.astype(np.float32), "source": src},
                       comments=(SOURCE_COMMENT,))
    (out / "calib.json").write_text(json.dumps(rig.calib_json(), indent=1))
    rig_from_tt = rig.cam_from_tt[0]
    (out / "turntable.json").write_text(json.dumps(
        {"version": 1, "source": "sim", "T_rig_from_tt": rig_from_tt.ravel().tolist()}, indent=1))
    (out / "angles.json").write_text(json.dumps(
        {"version": 1, "source": "sim", "theta_deg": {str(k): float(t) for k, t in enumerate(thetas_deg)}}, indent=1))
    return out
