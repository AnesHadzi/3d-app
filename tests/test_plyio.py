import struct

import numpy as np
import pytest

from scanapp.plyio import read_ply, read_vertices, write_vertices

FIRMWARE_HEADER = (b"ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\n"
                   b"element vertex 2\nproperty float x\nproperty float y\n"
                   b"property float z\nproperty float weight\nproperty uchar source\nend_header\n")


def test_reads_the_scanners_profile_format(tmp_path):
    body = struct.pack("<4fB", 1, 2, 3, 0.5, 2) + struct.pack("<4fB", -1.5, 0, 2, 0.25, 0)
    (tmp_path / "s.ply").write_bytes(FIRMWARE_HEADER + body)
    v = read_vertices(tmp_path / "s.ply")
    assert list(v) == ["x", "y", "z", "weight", "source"]
    np.testing.assert_allclose(v["x"], [1, -1.5])
    np.testing.assert_allclose(v["weight"], [0.5, 0.25])
    assert v["source"].tolist() == [2, 0]
    assert read_ply(tmp_path / "s.ply")[1] == ["source 0=cam0 1=cam1 2=both"]


def test_round_trip_and_empty(tmp_path):
    cols = {"x": np.array([1.5, 2.5], np.float32), "step": np.array([7, 1000], np.int32),
            "hits": np.array([3, 4], np.uint8)}
    write_vertices(tmp_path / "a.ply", cols)
    back = read_vertices(tmp_path / "a.ply")
    for k in cols:
        np.testing.assert_array_equal(back[k], cols[k])
    write_vertices(tmp_path / "e.ply", {"x": np.zeros(0, np.float32)})
    assert len(read_vertices(tmp_path / "e.ply")["x"]) == 0


def test_rejects_truncated_ascii_and_garbage(tmp_path):
    (tmp_path / "t.ply").write_bytes(FIRMWARE_HEADER + b"\0" * 10)
    with pytest.raises(ValueError, match="truncated"):
        read_vertices(tmp_path / "t.ply")
    (tmp_path / "a.ply").write_bytes(FIRMWARE_HEADER.replace(b"binary_little_endian", b"ascii"))
    with pytest.raises(ValueError, match="binary_little_endian"):
        read_vertices(tmp_path / "a.ply")
    (tmp_path / "n.ply").write_bytes(FIRMWARE_HEADER.replace(b"vertex 2", b"vertex -1"))
    with pytest.raises(ValueError, match="negative"):
        read_vertices(tmp_path / "n.ply")
    (tmp_path / "g.ply").write_bytes(b"hello")
    with pytest.raises(ValueError):
        read_vertices(tmp_path / "g.ply")


def test_reads_the_continuous_scan_format_with_colors(tmp_path):
    header = (b"ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\nelement vertex 2\n"
              b"property float x\nproperty float y\nproperty float z\nproperty float weight\nproperty uchar source\n"
              b"property uint frame\nproperty float u\nproperty float v\n"
              b"property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    body = (struct.pack("<4fBI2f3B", 1, 2, 3, 0.5, 2, 7, 100.5, 20.25, 10, 20, 30)
            + struct.pack("<4fBI2f3B", -1, 0, 2, 0.25, 2, 8, 1.0, 2.0, 255, 255, 255))
    assert struct.calcsize("<4fBI2f3B") == 32
    (tmp_path / "s.ply").write_bytes(header + body)
    v = read_vertices(tmp_path / "s.ply")
    assert v["frame"].tolist() == [7, 8]
    np.testing.assert_allclose(v["u"], [100.5, 1.0])
    assert v["red"].tolist() == [10, 255] and v["blue"].tolist() == [30, 255]
