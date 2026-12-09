import json

import numpy as np
import pytest

from scanapp import sim
from scanapp.fuse import fuse_project
from scanapp.plyio import read_vertices
from scanapp.project import ProjectError

C, R = np.array([8.0, 0, 25]), 20.0


def _fuse(p, out, **kw):
    return fuse_project(p, out, p / "calib.json", p / "turntable.json", p / "angles.json", **kw)


def test_noise_free_sphere_is_reproduced(sphere_project, tmp_path):
    r = _fuse(sphere_project, tmp_path)
    assert {"raw.ply", "mesh.stl", "mesh.ply", "mesh.obj", "points.ply", "report.json"} <= {p.name for p in tmp_path.iterdir()}
    pts = read_vertices(tmp_path / "points.ply")
    V = np.stack([pts["x"], pts["y"], pts["z"]], axis=1).astype(float)
    N = np.stack([pts["nx"], pts["ny"], pts["nz"]], axis=1)
    err = np.linalg.norm(V - C, axis=1) - R
    assert r["mesh"]["triangles"] > 10000
    assert abs(err.mean()) < 0.01 and np.sqrt(np.mean(err ** 2)) < 0.03
    assert np.mean(np.sum(N * (V - C), axis=1) > 0) > 0.99
    assert r["stop_check"]["flagged"] == []
    assert json.loads((tmp_path / "report.json").read_text())["points"] == r["points"]


def test_fusion_lowers_the_noise(tmp_path):
    p = sim.write_project(tmp_path / "p", sim.sphere(C, R), np.arange(0, 360, 1.0), np.arange(5.0, 45.0, 0.25),
                          noise_mm=0.03, seed=1)
    _fuse(p, tmp_path / "o")
    raw = read_vertices(tmp_path / "o" / "raw.ply")
    pts = read_vertices(tmp_path / "o" / "points.ply")
    rms = lambda v: np.sqrt(np.mean((np.linalg.norm(np.stack([v["x"], v["y"], v["z"]], 1) - C, axis=1) - R) ** 2))
    assert rms(pts) < 0.8 * rms(raw)


def test_a_stop_with_a_wrong_angle_is_flagged(tmp_path):
    p = sim.write_project(tmp_path / "p", sim.box([5, 3, 20], [15, 10, 15]), np.arange(0, 360, 1.0),
                          np.arange(5.0, 45.0, 0.25), noise_mm=0.03)
    assert _fuse(p, tmp_path / "ok")["stop_check"]["flagged"] == []
    a = json.loads((p / "angles.json").read_text())
    a["theta_deg"]["30"] += 2.0
    (p / "angles.json").write_text(json.dumps(a))
    assert 30 in _fuse(p, tmp_path / "bad")["stop_check"]["flagged"]


def test_sparse_stops_give_points_but_no_mesh(tmp_path):
    p = sim.write_project(tmp_path / "p", sim.sphere(C, R), np.array([0.0, 45.0]), np.arange(5.0, 45.0, 0.25))
    r = _fuse(p, tmp_path / "o")
    assert r["mesh"]["triangles"] == 0 and r["files"] == ["raw.ply"]
    assert any("no surface" in w for w in r["warnings"])


def test_non_finite_point_is_left_out_and_reported(tmp_path):
    from scanapp.plyio import read_ply, write_vertices
    p = sim.write_project(tmp_path / "p", sim.sphere(C, R), np.arange(0, 360, 5.0), np.arange(5.0, 45.0, 0.5))
    f = p / "profiles" / "step005.ply"
    v, comments = read_ply(f)
    v["x"][0] = np.nan
    write_vertices(f, v, tuple(comments))
    (tmp_path / "o").mkdir()
    (tmp_path / "o" / "report.json").write_text("stale")
    r = _fuse(p, tmp_path / "o")
    assert r["dropped_points"] == 1 and any("non-finite" in w for w in r["warnings"])
    assert (tmp_path / "o" / "report.json").read_text() != "stale"


def test_unknown_format_fails_before_writing(sphere_project, tmp_path):
    from scanapp.fuse import FuseOptions
    with pytest.raises(ValueError, match="formats"):
        _fuse(sphere_project, tmp_path / "o", opts=FuseOptions(formats=("xyz",)))
    assert not (tmp_path / "o").exists()


def test_empty_profiles_say_so(tmp_path):
    p = sim.write_project(tmp_path / "p", sim.sphere([500, 0, 25], 1), np.array([0.0, 1.0]), np.arange(5.0, 45.0, 1.0))
    r = _fuse(p, tmp_path / "o")
    assert r["points"] == 0 and any("no points" in w for w in r["warnings"])


def test_angles_need_a_turntable(sphere_project, tmp_path):
    with pytest.raises(ProjectError, match="turntable"):
        fuse_project(sphere_project, tmp_path, sphere_project / "calib.json", None, sphere_project / "angles.json")
