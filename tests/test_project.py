import json

import numpy as np
import pytest

from scanapp.plyio import write_vertices
from scanapp.project import SOURCE_COMMENT, ProjectError, load_angles, load_rig, load_stops


def _calib(path, R=np.eye(3), T=(-100.0, 0, 0)):
    path.write_text(json.dumps({"stereo": {"R": np.asarray(R).ravel().tolist(), "T": list(T)}}))
    return path


def _stop(dirpath, name, n=2, x=None, source=None, comments=(SOURCE_COMMENT,)):
    (dirpath / "profiles").mkdir(exist_ok=True)
    z = np.zeros(n, np.float32)
    write_vertices(dirpath / "profiles" / name,
                   {"x": z if x is None else np.asarray(x, np.float32), "y": z, "z": z + 1, "weight": z + 1,
                    "source": np.zeros(n, np.uint8) if source is None else np.asarray(source, np.uint8)}, comments)


def test_camera_centers_from_stereo_extrinsics(tmp_path):
    rig = load_rig(_calib(tmp_path / "c.json"), None)
    np.testing.assert_allclose(rig.centers, [[0, 0, 0], [100, 0, 0]])   # X_cam1 = X_cam0 + T
    np.testing.assert_allclose(rig.T_tt_from_rig, np.eye(4))
    R = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])   # 90° about z: -Rᵀ·T differs from -R·T
    rig = load_rig(_calib(tmp_path / "c2.json", R, (-100.0, 0, 0)), None)
    np.testing.assert_allclose(rig.centers[1], [0, -100, 0], atol=1e-12)


def test_turntable_must_be_rigid(tmp_path):
    M = np.eye(4)
    M[:3, 3] = [1, 2, 3]
    (tmp_path / "t.json").write_text(json.dumps({"T_rig_from_tt": M.ravel().tolist()}))
    rig = load_rig(_calib(tmp_path / "c.json"), tmp_path / "t.json")
    np.testing.assert_allclose(rig.T_tt_from_rig[:3, 3], [-1, -2, -3])
    M[0, 0] = 2
    (tmp_path / "t.json").write_text(json.dumps({"T_rig_from_tt": M.ravel().tolist()}))
    with pytest.raises(ProjectError, match="rigid"):
        load_rig(tmp_path / "c.json", tmp_path / "t.json")


def test_stops_sorted_by_number_with_angles(tmp_path):
    for name in ["step1000.ply", "step002.ply", "step000.ply", "notes.ply"]:
        _stop(tmp_path, name)
    stops = load_stops(tmp_path, step_deg=0.5)
    assert [s.step for s in stops] == [0, 2, 1000]
    assert [s.theta_deg for s in stops] == [0.0, 1.0, 500.0]
    (tmp_path / "a.json").write_text(json.dumps({"theta_deg": {"0": 0.1, "2": 2.2, "1000": 7}}))
    assert [s.theta_deg for s in load_stops(tmp_path, load_angles(tmp_path / "a.json"))] == [0.1, 2.2, 7.0]
    assert [s.theta_deg for s in load_stops(tmp_path, step_deg=0)] == [0.0, 0.0, 0.0]
    with pytest.raises(ProjectError, match="no angles"):
        load_stops(tmp_path)


def test_one_stop_needs_no_angle(tmp_path):
    _stop(tmp_path, "step003.ply")
    assert [s.theta_deg for s in load_stops(tmp_path)] == [0.0]


def test_profiles_without_the_source_marker_are_refused(tmp_path):
    _stop(tmp_path, "step000.ply", comments=())
    with pytest.raises(ProjectError, match="step000.ply.*scanner profile"):
        load_stops(tmp_path)


def test_bad_source_names_the_file_and_non_finite_points_are_dropped(tmp_path):
    _stop(tmp_path, "step000.ply", n=3, x=[0, np.nan, 1])
    s = load_stops(tmp_path)[0]
    assert len(s.xyz) == 2 and s.dropped == 1
    _stop(tmp_path, "step000.ply", source=[0, 3])
    with pytest.raises(ProjectError, match="step000.ply: unknown point source 3"):
        load_stops(tmp_path)


def test_non_finite_angle_is_an_error(tmp_path):
    (tmp_path / "a.json").write_text('{"theta_deg": {"0": NaN}}')
    with pytest.raises(ProjectError, match="finite"):
        load_angles(tmp_path / "a.json")


def test_missing_things_are_errors(tmp_path):
    with pytest.raises(ProjectError, match="no profiles"):
        load_stops(tmp_path)
    _stop(tmp_path, "step005.ply")
    with pytest.raises(ProjectError, match="no angle for step 5"):
        load_stops(tmp_path, {0: 0.0})
    with pytest.raises(ProjectError, match="cannot read"):
        load_rig(tmp_path / "missing.json", None)
