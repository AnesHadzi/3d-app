"""Spec D2: profile points into the turntable frame with the stop's angle θ."""
import numpy as np

from scanapp.project import Rig, Stop


def rot_z(deg: float) -> np.ndarray:
    a = np.radians(deg)
    M = np.eye(4)
    M[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
    return M


def apply(M: np.ndarray, X: np.ndarray) -> np.ndarray:
    return X @ M[:3, :3].T + M[:3, 3]


def ray_origins(rig: Rig, source: np.ndarray) -> np.ndarray:
    """The camera each point was seen from: cam0, cam1, or the midpoint of both for two-camera points."""
    if np.any(source > 2):
        raise ValueError(f"unknown point source {int(source.max())} (expected 0, 1 or 2)")
    table = np.stack([rig.centers[0], rig.centers[1], rig.centers.mean(axis=0)])
    return table[source]


def place(rig: Rig, stop: Stop) -> tuple[np.ndarray, np.ndarray]:
    """Points and their ray origins in the turntable (object) frame: X_t = Rot_z(-θ) · T_tt←rig · X_rig."""
    M = rot_z(-stop.theta_deg) @ rig.T_tt_from_rig
    return apply(M, stop.xyz), apply(M, ray_origins(rig, stop.source))
