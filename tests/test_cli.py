from scanapp.cli import main


def test_simulate_then_fuse(tmp_path, capsys):
    assert main(["simulate", str(tmp_path / "p"), "--shape", "box", "--step-deg", "2"]) == 0
    assert main(["fuse", str(tmp_path / "p"), "--formats", "stl", "--voxel", "0.4"]) == 0
    assert (tmp_path / "p" / "fused" / "mesh.stl").is_file()
    assert "triangles" in capsys.readouterr().out


def test_errors_exit_1(tmp_path, capsys):
    assert main(["fuse", str(tmp_path)]) == 1
    assert "error:" in capsys.readouterr().err
