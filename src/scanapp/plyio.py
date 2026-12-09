"""Binary little-endian PLY vertex I/O (the scanner's profile files and our point outputs)."""
from pathlib import Path

import numpy as np

_TO_NP = {"char": "i1", "uchar": "u1", "int8": "i1", "uint8": "u1", "short": "<i2", "ushort": "<u2",
          "int": "<i4", "uint": "<u4", "int32": "<i4", "uint32": "<u4", "float": "<f4", "float32": "<f4",
          "double": "<f8", "float64": "<f8"}
_TO_PLY = {"i1": "char", "u1": "uchar", "i2": "short", "u2": "ushort", "i4": "int", "u4": "uint",
           "f4": "float", "f8": "double"}


def read_vertices(path: Path) -> dict[str, np.ndarray]:
    """Vertex properties by name. Only binary_little_endian; the vertex element must come first."""
    return read_ply(path)[0]


def read_ply(path: Path) -> tuple[dict[str, np.ndarray], list[str]]:
    """Vertex properties by name, and the header's comment lines (without the word 'comment')."""
    raw = Path(path).read_bytes()
    end = raw.find(b"end_header\n")
    if not raw.startswith(b"ply\n") or end < 0:
        raise ValueError(f"not a PLY file or header incomplete: {path}")
    n, props, fmt, in_vertex, comments = None, [], None, False, []
    for line in raw[:end].decode("ascii").splitlines()[1:]:
        t = line.split()
        if not t:
            continue
        if t[0] == "comment":
            comments.append(line[len("comment"):].strip())
            continue
        if t[0] == "format":
            fmt = t[1]
        elif t[0] == "element":
            in_vertex = t[1] == "vertex"
            if in_vertex:
                n = int(t[2])
                if n < 0:
                    raise ValueError(f"negative vertex count: {path}")
            elif n is None:
                raise ValueError(f"element '{t[1]}' before vertex: {path}")
        elif t[0] == "property" and in_vertex:
            if t[1] == "list" or t[1] not in _TO_NP:
                raise ValueError(f"unsupported vertex property '{line}': {path}")
            props.append((t[2], _TO_NP[t[1]]))
    if fmt != "binary_little_endian":
        raise ValueError(f"only binary_little_endian PLY is supported, got {fmt}: {path}")
    if n is None:
        raise ValueError(f"no vertex element: {path}")
    dt = np.dtype(props)
    body = raw[end + len(b"end_header\n"):]
    if len(body) < n * dt.itemsize:
        raise ValueError(f"PLY truncated: {path}")
    data = np.frombuffer(body, dtype=dt, count=n)
    return {name: data[name].copy() for name, _ in props}, comments


def write_vertices(path: Path, columns: dict[str, np.ndarray], comments: tuple[str, ...] = ()) -> None:
    """One vertex property per column, in the given order. All columns must have the same length."""
    names = list(columns)
    n = len(columns[names[0]]) if names else 0
    dt = np.dtype([(k, np.asarray(columns[k]).dtype.newbyteorder("<")) for k in names])
    data = np.empty(n, dtype=dt)
    header = "ply\nformat binary_little_endian 1.0\n" + "".join(f"comment {c}\n" for c in comments)
    header += f"element vertex {n}\n"
    for k in names:
        col = np.asarray(columns[k])
        if len(col) != n:
            raise ValueError(f"column '{k}' has {len(col)} values, expected {n}")
        data[k] = col
        header += f"property {_TO_PLY[col.dtype.str[1:]]} {k}\n"
    header += "end_header\n"
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(data.tobytes())
