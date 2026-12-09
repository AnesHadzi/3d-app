"""Spec D5: marching cubes on the sparse TSDF, chunk by chunk, then clean up and export."""
from itertools import product
from pathlib import Path

import numpy as np
import open3d as o3d
from skimage.measure import marching_cubes

from scanapp.tsdf import Voxels, pack

CHUNK = 64


def extract(v: Voxels, voxel: float) -> tuple[np.ndarray, np.ndarray]:
    """Vertices (mm, turntable frame) and triangles of the zero surface. Only cubes whose 8 corners
    were all observed are meshed, so the surface ends at the edge of the data instead of closing."""
    if len(v.D) == 0:
        return np.empty((0, 3)), np.empty((0, 3), np.int64)
    chunk = np.floor_divide(v.ijk, CHUNK)
    local = v.ijk - chunk * CHUNK
    cs, ls, ds = [], [], []
    for o in product((0, 1), repeat=3):   # a voxel on a chunk's low face is also the high face of its neighbor
        o = np.array(o)
        sel = np.all((local == 0) | (o == 0), axis=1)
        cs.append(chunk[sel] - o)
        ls.append(local[sel] + o * CHUNK)
        ds.append(v.D[sel])
    c, loc, d = np.concatenate(cs), np.concatenate(ls), np.concatenate(ds)
    ck = pack(c)
    order = np.argsort(ck, kind="stable")
    ck, c, loc, d = ck[order], c[order], loc[order], d[order]
    starts = np.flatnonzero(np.r_[True, ck[1:] != ck[:-1]])
    ends = np.r_[starts[1:], len(ck)]
    verts, faces, nv = [], [], 0
    n = CHUNK + 1
    for s, e in zip(starts, ends):
        dd = d[s:e]
        if dd.min() > 0 or dd.max() < 0:
            continue
        vol = np.ones((n, n, n))
        obs = np.zeros((n, n, n), bool)
        li = loc[s:e]
        vol[li[:, 0], li[:, 1], li[:, 2]] = dd
        obs[li[:, 0], li[:, 1], li[:, 2]] = True
        cube = np.ones((n - 1,) * 3, bool)
        for o in product((0, 1), repeat=3):
            cube &= obs[o[0]:n - 1 + o[0], o[1]:n - 1 + o[1], o[2]:n - 1 + o[2]]
        if not cube.any():
            continue
        mask = np.zeros((n, n, n), bool)   # skimage tests a cube [i, i+1] at its high corner i+1
        mask[1:, 1:, 1:] = cube
        try:
            vv, ff, _, _ = marching_cubes(vol, level=0.0, spacing=(voxel,) * 3, mask=mask,
                                          gradient_direction="descent", allow_degenerate=False)
        except (ValueError, RuntimeError):
            continue
        verts.append(vv + (c[s] * CHUNK + 0.5) * voxel)
        faces.append(ff + nv)
        nv += len(vv)
    if not verts:
        return np.empty((0, 3)), np.empty((0, 3), np.int64)
    V, F = np.concatenate(verts), np.concatenate(faces)
    q = np.round(V / (voxel * 1e-3)).astype(np.int64)        # chunk borders produce duplicate vertices
    _, first, inv = np.unique(q, axis=0, return_index=True, return_inverse=True)
    V, F = V[first], inv.reshape(-1)[F]
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    return V, F


def clean(V: np.ndarray, F: np.ndarray, min_triangles: int) -> o3d.geometry.TriangleMesh:
    """Drops degenerate triangles and connected parts smaller than min_triangles; adds normals."""
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(V), o3d.utility.Vector3iVector(F.astype(np.int32)))
    m.remove_degenerate_triangles()
    m.remove_duplicated_triangles()
    if len(m.triangles):
        ids, counts, _ = m.cluster_connected_triangles()
        ids, counts = np.asarray(ids), np.asarray(counts)
        m.remove_triangles_by_mask(counts[ids] < min_triangles)
    m.remove_unreferenced_vertices()
    m.compute_vertex_normals()
    m.compute_triangle_normals()
    return m


def save(m: o3d.geometry.TriangleMesh, out_dir: Path, formats: list[str]) -> list[Path]:
    paths = []
    for fmt in formats:
        p = Path(out_dir) / f"mesh.{fmt}"
        mm = m
        if fmt == "obj":   # OBJ has no triangle normals; Open3D warns if they are present
            mm = o3d.geometry.TriangleMesh(m)
            mm.triangle_normals = o3d.utility.Vector3dVector(np.empty((0, 3)))
        if not o3d.io.write_triangle_mesh(str(p), mm, write_ascii=False):
            raise OSError(f"cannot write {p}")
        paths.append(p)
    return paths
