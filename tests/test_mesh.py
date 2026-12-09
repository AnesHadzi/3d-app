import numpy as np

from scanapp import mesh
from scanapp.tsdf import Voxels


def _grid_voxels(lo, hi, sdf, voxel):
    r = np.arange(lo, hi)
    ijk = np.stack(np.meshgrid(r, r, r, indexing="ij"), axis=-1).reshape(-1, 3)
    D = sdf((ijk + 0.5) * voxel)
    n = len(D)
    return Voxels(ijk, D, np.ones(n), np.ones(n), np.zeros(n))


def test_sphere_across_chunk_borders_is_closed_and_outward():
    voxel, r = 0.5, 10.0
    v = _grid_voxels(-30, 30, lambda X: np.linalg.norm(X, axis=1) - r, voxel)   # spans 8 chunks
    V, F = mesh.extract(v, voxel)
    m = mesh.clean(V, F, 10)
    Vm, N = np.asarray(m.vertices), np.asarray(m.vertex_normals)
    assert np.abs(np.linalg.norm(Vm, axis=1) - r).max() < 0.02
    assert m.is_watertight()                                    # chunk seams merged
    assert np.mean(np.sum(N * Vm, axis=1) > 0) > 0.99           # normals point out (toward positive D)


def test_unobserved_voxels_are_not_meshed():
    voxel = 0.5
    v = _grid_voxels(-10, 10, lambda X: X[:, 2] - 0.1, voxel)  # plane z = 0.1
    keep = ~((v.ijk[:, 0] == 0) & (v.ijk[:, 1] == 0))           # drop the voxel column centered at x = y = 0.25
    V, F = mesh.extract(v.select(keep), voxel)
    np.testing.assert_allclose(V[:, 2], 0.1, atol=1e-5)   # skimage returns float32
    c = V[F].mean(axis=1)
    near = lambda a: (a > -0.25) & (a < 0.75)                   # cubes that have the dropped column as a corner
    assert not np.any(near(c[:, 0]) & near(c[:, 1]))
    assert len(F) == 2 * (19 * 19 - 4)                           # everything else is meshed


def test_empty_and_no_crossing():
    voxel = 0.5
    assert mesh.extract(_grid_voxels(0, 4, lambda X: X[:, 0] + 100, voxel), voxel)[1].shape == (0, 3)
    assert mesh.extract(_grid_voxels(0, 0, lambda X: X[:, 0], voxel), voxel)[1].shape == (0, 3)
