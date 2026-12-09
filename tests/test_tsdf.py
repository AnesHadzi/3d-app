import numpy as np
import pytest

from scanapp.tsdf import SparseTSDF, filter_voxels, pack, unpack


def test_pack_round_trip_with_negatives():
    ijk = np.array([[0, 0, 0], [-5, 7, -1048576], [1048575, -1, 3]])
    np.testing.assert_array_equal(unpack(pack(ijk)), ijk)
    with pytest.raises(ValueError):
        pack(np.array([[1 << 20, 0, 0]]))


def test_flat_wall_seen_head_on_gives_exact_distances():
    # Points on the plane z = 0, camera far up the +z axis: the projective distance is the height.
    g = np.arange(-5, 5, 0.1)
    xx, yy = np.meshgrid(g, g)
    pts = np.stack([xx.ravel(), yy.ravel(), np.zeros(xx.size)], axis=1)
    origins = pts + [0, 0, 1e6]
    t = SparseTSDF(0.25, 1.0)
    t.integrate(pts, origins, np.ones(len(pts)))
    v = filter_voxels(t.voxels(), 1.0, None)
    zc = (v.ijk[:, 2] + 0.5) * 0.25
    assert len(v.D) > 1000
    np.testing.assert_allclose(v.D, zc, atol=1e-6)
    assert np.all(np.abs(zc) <= 1.0 + 0.125)


def test_filter_drops_rarely_seen_and_disagreeing_voxels():
    t = SparseTSDF(1.0, 1.0)
    t.integrate(np.array([[0.3, 0.3, 0.3]]), np.array([[0.3, 0.3, 10]]), np.ones(1))
    v = t.voxels()
    assert filter_voxels(v, 1.0, None).D.size < v.D.size        # trilinear shares < 1 are dropped
    t.integrate(np.array([[0.3, 0.3, 0.3]]), np.array([[0.3, 0.3, -10]]), np.ones(1))   # opposite view
    assert filter_voxels(t.voxels(), 0.0, 0.1).D.size < t.voxels().D.size


def test_bad_inputs_are_skipped_or_refused():
    t = SparseTSDF(0.25, 1.0)
    t.integrate(np.array([[np.nan, 0, 0], [0, 0, 0]]), np.array([[0, 0, 1], [0, 0, 0]]), np.ones(2))
    assert t.voxels().D.size == 0   # NaN point and zero-length ray
    with pytest.raises(ValueError):
        SparseTSDF(0.5, 0.25)
