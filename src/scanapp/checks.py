"""Spec D6: each stop against the fused surface, and how often each part of the surface was seen."""
import numpy as np
from scipy.spatial import cKDTree

from scanapp.tsdf import Voxels, pack


def stop_residual(V: np.ndarray, normals: np.ndarray, pts: np.ndarray, max_mm: float) -> dict:
    """Signed distance of a stop's points to the mesh (nearest vertex, along its normal)."""
    if len(V) == 0 or len(pts) == 0:
        return {"n": 0, "mean_mm": None, "rms_mm": None}
    d, i = cKDTree(V).query(pts, distance_upper_bound=max_mm)
    ok = np.isfinite(d)
    if not ok.any():
        return {"n": 0, "mean_mm": None, "rms_mm": None}
    sd = np.sum((pts[ok] - V[i[ok]]) * normals[i[ok]], axis=1)
    return {"n": int(ok.sum()), "mean_mm": float(sd.mean()), "rms_mm": float(np.sqrt(np.mean(sd ** 2)))}


def vertex_hits(V: np.ndarray, vox: Voxels, voxel: float) -> np.ndarray:
    """Ray samples (≈ points) in the voxel nearest each vertex; 0 where there is none."""
    if len(V) == 0:
        return np.zeros(0, np.int64)
    keys = pack(vox.ijk)
    order = np.argsort(keys)
    sk = keys[order]
    q = pack(np.floor(V / voxel).astype(np.int64))
    pos = np.clip(np.searchsorted(sk, q), 0, len(sk) - 1)
    found = sk[pos] == q
    return np.where(found, vox.N[order][pos], 0)
