import numpy as np

from scanapp import sim


def test_sphere_profile_lies_on_the_sphere_in_the_laser_plane():
    rig = sim.SimRig.default()
    f = sim.sphere([8, 0, 25], 20)
    X, w, src = sim.profile(f, rig, 30.0, np.arange(5.0, 45.0, 0.5), 0.0, np.random.default_rng(0))
    M = np.linalg.inv(rig.cam_from_tt[0])
    Xt = X @ M[:3, :3].T + M[:3, 3]                     # back to the turntable frame
    np.testing.assert_allclose(Xt[:, 1], 0, atol=1e-4)  # in the laser plane y = 0
    R = sim.rot_z(-30.0)
    assert np.abs(f(Xt @ R[:3, :3].T)).max() < 1e-3     # on the object turned by 30°
    assert len(X) > 50 and np.mean(src == 2) > 0.8      # the front of a sphere: mostly both cameras
    np.testing.assert_allclose(w, np.where(src == 2, 1.0, 1 / 1.96))


def test_project_files(tmp_path):
    sim.write_project(tmp_path, sim.box([0, 0, 20], [10, 10, 10]), np.array([0.0, 90.0]), np.arange(12.0, 28.0, 1.0))
    for name in ["profiles/step000.ply", "profiles/step001.ply", "calib.json", "turntable.json", "angles.json"]:
        assert (tmp_path / name).is_file()
