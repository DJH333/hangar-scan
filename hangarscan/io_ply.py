"""Binary PLY read/write in the same layout as GMR's sample scan.ply:
float x, float y, float z, uchar sensor.
"""
from __future__ import annotations

import numpy as np

_DT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("sensor", "u1")])


def write_ply(path, xyz, sensor_ids=None, comment="hangar-scan stitched point cloud"):
    xyz = np.asarray(xyz, dtype=np.float64)
    n = len(xyz)
    arr = np.empty(n, dtype=_DT)
    arr["x"], arr["y"], arr["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    arr["sensor"] = 0 if sensor_ids is None else np.asarray(sensor_ids, dtype=np.uint8)
    header = (
        "ply\nformat binary_little_endian 1.0\n"
        f"comment {comment}\n"
        f"element vertex {n}\n"
        "property float x\nproperty float y\nproperty float z\n"
        "property uchar sensor\nend_header\n"
    )
    with open(path, "wb") as f:
        f.write(header.encode("ascii"))
        f.write(arr.tobytes())


def read_ply(path):
    """Minimal reader for binary little-endian PLY vertex clouds (x, y, z [+ extras])."""
    with open(path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            line = f.readline()
            if not line:
                raise ValueError("bad PLY header")
            header += line
        lines = header.decode("ascii").splitlines()
        n = 0
        props = []
        tmap = {"float": "<f4", "float32": "<f4", "double": "<f8", "uchar": "u1",
                "uint8": "u1", "int": "<i4", "uint": "<u4", "short": "<i2", "ushort": "<u2"}
        in_vertex = False
        for ln in lines:
            p = ln.split()
            if p[:2] == ["element", "vertex"]:
                n = int(p[2]); in_vertex = True
            elif p[0] == "element":
                in_vertex = False
            elif p[0] == "property" and in_vertex:
                props.append((p[2], tmap[p[1]]))
        data = np.frombuffer(f.read(n * np.dtype(props).itemsize), dtype=np.dtype(props), count=n)
    xyz = np.stack([data["x"], data["y"], data["z"]], axis=1).astype(np.float64)
    return xyz, data
