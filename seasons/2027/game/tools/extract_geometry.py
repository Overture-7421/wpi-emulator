#!/usr/bin/env python3
"""Dev-time geometry extractor for STORMY SEAS (game_2027).

Reads an exported Onshape Part Studio GLB (not committed to the repo), transforms CAD coordinates
(center origin, Blue wall at +X) into WPILib field coordinates (Blue wall at X=0, +X toward Red,
180-degree rotation about field center: fx = 8.27 - cx, fy = 4.00 - cy, fz = cz), and prints
named structure AABBs for field_dimensions.h.

Usage:
    python extract_geometry.py path/to/Part_Studio_1.glb
"""
from __future__ import annotations

import json
import re
import struct
import sys
from pathlib import Path

HALF_L = 8.27
HALF_W = 4.00


def _ident():
    return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def _mul(a, c):
    return [sum(a[k * 4 + r] * c[col * 4 + k] for k in range(4)) for col in range(4) for r in range(4)]


def _local(n):
    if "matrix" in n:
        return n["matrix"]
    t = n.get("translation", [0, 0, 0])
    x, y, z, w = n.get("rotation", [0, 0, 0, 1])
    s = n.get("scale", [1, 1, 1])
    r = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m = [0.0] * 16
    for c in range(3):
        for rr in range(3):
            m[c * 4 + rr] = r[rr][c] * s[c]
    m[12], m[13], m[14], m[15] = t[0], t[1], t[2], 1.0
    return m


def extract(glb_path: Path) -> dict[str, tuple[list[float], list[float]]]:
    data = glb_path.read_bytes()
    clen, _ = struct.unpack("<I4s", data[12:20])
    j = json.loads(data[20 : 20 + clen].decode("utf-8"))
    nodes, meshes, acc = j["nodes"], j["meshes"], j["accessors"]
    by_part: dict[str, list[list[float]]] = {}

    def visit(idx: int, parent: list[float]) -> None:
        n = nodes[idx]
        w = _mul(parent, _local(n))
        if "mesh" in n:
            base = re.sub(r"_[0-9a-f]{6}$", "", n.get("name", ""))
            for p in meshes[n["mesh"]]["primitives"]:
                a = acc[p["attributes"]["POSITION"]]
                mn, mx = a["min"], a["max"]
                g = by_part.setdefault(base, [[1e9] * 3, [-1e9] * 3])
                for cx in (mn[0], mx[0]):
                    for cy in (mn[1], mx[1]):
                        for cz in (mn[2], mx[2]):
                            vx = w[0] * cx + w[4] * cy + w[8] * cz + w[12]
                            vy = w[1] * cx + w[5] * cy + w[9] * cz + w[13]
                            vz = w[2] * cx + w[6] * cy + w[10] * cz + w[14]
                            fx, fy, fz = HALF_L - vx, HALF_W - vy, vz
                            for k, val in enumerate((fx, fy, fz)):
                                g[0][k] = min(g[0][k], val)
                                g[1][k] = max(g[1][k], val)
        for c in n.get("children", []):
            visit(c, w)

    for root in j["scenes"][0]["nodes"]:
        visit(root, _ident())
    return {k: (v[0], v[1]) for k, v in by_part.items()}


def main() -> int:
    if len(sys.argv) < 2:
        print("Usage: extract_geometry.py <Part Studio 1.glb>", file=sys.stderr)
        return 2
    parts = extract(Path(sys.argv[1]))
    for name in sorted(parts):
        if name.startswith("Gold Doubloon") or name.startswith("Part ") or "Stanchion" in name:
            continue
        mn, mx = parts[name]
        print(f"{name:44s} min={[round(v, 3) for v in mn]} max={[round(v, 3) for v in mx]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
