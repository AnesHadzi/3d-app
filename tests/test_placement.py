import numpy as np
import pytest

from scanapp.placement import place, ray_origins, rot_z
from scanapp.project import Rig, Stop

RIG = Rig(np.array([[0.0, 0, 0], [100.0, 0, 0]]), np.eye(4))


def test_rot_z_turns_counterclockwise():
    np.testing.assert_allclose(rot_z(90)[:3, :3] @ [1, 0, 0], [0, 1, 0], atol=1e-12)


def test_place_undoes_the_turntable_angle():
    # The object turned by +90° shows its point (1, 0, 0) at (0, 1, 0); placing must bring it back.
    stop = Stop(0, 90.0, np.array([[0.0, 1, 0]]), np.ones(1), np.array([0], np.uint8))
    P, O = place(RIG, stop)
    np.testing.assert_allclose(P, [[1, 0, 0]], atol=1e-12)
    np.testing.assert_allclose(O, [[0, 0, 0]], atol=1e-12)


def test_place_applies_the_turntable_transform_before_the_angle():
    # Turntable frame = rig frame shifted by (10, 0, 0): T_tt←rig subtracts it, then Rot_z(-θ) turns.
    T = np.eye(4)
    T[:3, 3] = [-10.0, 0, 0]
    rig = Rig(RIG.centers, T)
    stop = Stop(0, 90.0, np.array([[10.0, 1, 0]]), np.ones(1), np.array([0], np.uint8))
    P, O = place(rig, stop)
    np.testing.assert_allclose(P, [[1, 0, 0]], atol=1e-12)        # the other order would give (1, -10+..)
    np.testing.assert_allclose(O, [[0, 10, 0]], atol=1e-12)       # cam0 at rig (0,0,0) -> tt (-10,0,0) -> turned


def test_ray_origin_per_source():
    np.testing.assert_allclose(ray_origins(RIG, np.array([0, 1, 2], np.uint8)), [[0, 0, 0], [100, 0, 0], [50, 0, 0]])
    with pytest.raises(ValueError, match="unknown point source 3"):
        ray_origins(RIG, np.array([3], np.uint8))
