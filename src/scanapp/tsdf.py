"""Spec D3/D4: sparse TSDF. Each point walks its camera ray ±trunc and adds a weighted signed distance."""
from dataclasses import dataclass

from itertools import product

import numpy as np

_OFF = 1 << 20   # voxel indices must lie in [-2^20, 2^20): ±105 m at 0.1 mm


def pack(ijk: np.ndarray) -> np.ndarray:
    if ijk.size and (ijk.min() < -_OFF or ijk.max() >= _OFF):
        raise ValueError("voxel index out of range")
    u = (ijk + _OFF).astype(np.int64)
    return (u[:, 0] << 42) | (u[:, 1] << 21) | u[:, 2]


def unpack(keys: np.ndarray) -> np.ndarray:
    m = (1 << 21) - 1
    return np.stack([(keys >> 42) & m, (keys >> 21) & m, keys & m], axis=1) - _OFF


@dataclass
class Voxels:
    ijk: np.ndarray   # (M, 3) int64; voxel i covers [i·v, (i+1)·v), its value sits at the center
    D: np.ndarray     # weighted mean signed distance, mm, positive toward the camera
    W: np.ndarray     # summed weight
    N: np.ndarray     # summed trilinear shares: about the number of points whose ray crossed the voxel
    std: np.ndarray   # weighted standard deviation of the distances, mm

    def select(self, keep: np.ndarray) -> "Voxels":
        return Voxels(self.ijk[keep], self.D[keep], self.W[keep], self.N[keep], self.std[keep])


class SparseTSDF:
    def __init__(self, voxel_mm: float, trunc_mm: float, batch: int = 4_000_000):
        if voxel_mm <= 0 or trunc_mm < voxel_mm:
            raise ValueError("need voxel > 0 and trunc >= voxel")
        self.voxel, self.trunc, self.batch = voxel_mm, trunc_mm, batch
        m = int(np.floor(trunc_mm / voxel_mm + 1e-9))
        self._t = np.arange(-m, m + 1) * voxel_mm   # one sample per voxel length along the ray
        self._keys = np.empty(0, np.int64)
        self._sums = np.empty((0, 4))                # Σw, Σw·d, Σw·d², Σ trilinear share (≈ points)
        self._pending: list[tuple[np.ndarray, np.ndarray]] = []
        self._pending_n = 0

    def integrate(self, pts: np.ndarray, origins: np.ndarray, weights: np.ndarray) -> None:
        """origins: the camera center each point was seen from (same frame as pts). The ray from the point
        toward the camera is sampled every voxel length within ±trunc; each sample is splatted trilinearly
        to its 8 voxels with the projective distance dot(center - point, ray), positive toward the camera."""
        u = origins - pts
        norm = np.linalg.norm(u, axis=1)
        ok = np.isfinite(pts).all(axis=1) & (norm > 0) & np.isfinite(weights) & (weights > 0)
        pts, u, w = pts[ok], u[ok] / norm[ok, None], weights[ok]
        per = max(1, self.batch // (8 * len(self._t)))
        for a in range(0, len(pts), per):
            p, uu, ww = pts[a:a + per], u[a:a + per], w[a:a + per]
            S = p[:, None, :] + self._t[None, :, None] * uu[:, None, :]       # (n, m, 3) samples on the ray
            g = S / self.voxel - 0.5                                         # in voxel-center coordinates
            base = np.floor(g).astype(np.int64)
            frac = g - base
            for o in product((0, 1), repeat=3):                              # trilinear splat to 8 voxels
                o = np.array(o)
                tri = np.prod(np.where(o == 1, frac, 1 - frac), axis=2)       # (n, m)
                ijk = base + o
                center = (ijk + 0.5) * self.voxel
                d = np.einsum("nmk,nk->nm", center - p[:, None, :], uu)     # projective distance at the center
                wv = tri * ww[:, None]
                ok = (np.abs(d) <= self.trunc) & (wv > 0)
                d, wv = d[ok], wv[ok]
                self._pending.append((pack(ijk[ok]), np.stack([wv, wv * d, wv * d * d, tri[ok]], axis=1)))
                self._pending_n += len(d)
            if self._pending_n >= self.batch:
                self._reduce()

    def _reduce(self) -> None:
        if not self._pending:
            return
        keys = np.concatenate([self._keys] + [k for k, _ in self._pending])
        sums = np.concatenate([self._sums] + [s for _, s in self._pending])
        self._pending, self._pending_n = [], 0
        self._keys, inv = np.unique(keys, return_inverse=True)
        self._sums = np.stack([np.bincount(inv, weights=sums[:, c], minlength=len(self._keys))
                               for c in range(4)], axis=1)

    def voxels(self) -> Voxels:
        self._reduce()
        sw, swd, swdd, n = self._sums.T
        D = swd / sw
        std = np.sqrt(np.maximum(swdd / sw - D * D, 0))
        return Voxels(unpack(self._keys), D, sw, n, std)


def filter_voxels(v: Voxels, min_hits: int, max_std_mm: float | None) -> Voxels:
    """Spec D4: drop voxels seen too few times, and voxels whose distances disagree."""
    keep = v.N >= min_hits
    if max_std_mm is not None:
        keep &= v.std <= max_std_mm
    return v.select(keep)
