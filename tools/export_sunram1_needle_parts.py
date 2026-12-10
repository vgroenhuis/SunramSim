#!/usr/bin/env python3
"""Export the Sunram 1 needle holder parts as one STL in the needle-carriage frame of
js/robots/hexapodVisual.js (origin at the needle tip at zero insertion, +x along the insertion,
+z up, the platform's +y to the left).

    python3 tools/export_sunram1_needle_parts.py back_holder.STEP biopsy_hole_mount.STEP models/sunram1/needleHolder.stl

Parts (SolidWorks STEP, mm, +y up from the base):
  - back holder: its 9.4 mm bore (axis along x at y = 52.5) takes the rear of the needle holder,
    whose end rests against the wall at x = -30. It stands on the insertion rail.
  - biopsy hole mount: the needle passes its hole (axis along z at y = 34) and the nozzle in front
    of the wall (z = -28 ... -13); the holder's front sits in the countersink at z = -13. It stands
    on an 18.5 mm block on the rail, so that both axes line up.
The needle holder (gun) runs from 265 mm to 115 mm behind the tip (hexapodVisual.js).
Needs OCP (cadquery-ocp).
"""
import struct
import sys

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

GUN_REAR, GUN_FRONT = -265.0, -115.0   # needle frame x of the holder's ends
AXIS_BACK, AXIS_FRONT = 52.5, 34.0     # needle axis height above each part's base
RAIL_TOP = -AXIS_BACK                  # the back holder stands on the rail


def triangles(path):
    r = STEPControl_Reader()
    r.ReadFile(path)
    r.TransferRoots()
    shape = r.OneShape()
    BRepMesh_IncrementalMesh(shape, 0.1, False, 0.3, True)
    out = []
    e = TopExp_Explorer(shape, TopAbs_FACE)
    while e.More():
        face = TopoDS.Face_s(e.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri:
            tr = loc.Transformation()
            P = np.array([[p.X(), p.Y(), p.Z()] for p in (tri.Node(i).Transformed(tr) for i in range(1, tri.NbNodes() + 1))])
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                out.append([P[a - 1], P[c - 1], P[b - 1]] if rev else [P[a - 1], P[b - 1], P[c - 1]])
        e.Next()
    return np.array(out)


def place(T, R, t):
    return T @ np.array(R).T + np.array(t)


def box(x0, x1, y0, y1, z0, z1):
    v = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v[np.array(f)]


def write_stl(path, T):
    with open(path, 'wb') as fh:
        fh.write(b'\0' * 80)
        fh.write(struct.pack('<I', len(T)))
        for t in T:
            n = np.cross(t[1] - t[0], t[2] - t[0])
            n = n / (np.linalg.norm(n) or 1)
            fh.write(struct.pack('<12fH', *n, *t[0], *t[1], *t[2], 0))


def main(back_path, front_path, out_path):
    # Back holder: local x -> +x, local y -> +z, local z -> -y; its wall's inner face (x = -30) at the holder's rear.
    back = place(triangles(back_path), [[1, 0, 0], [0, 0, -1], [0, 1, 0]], [GUN_REAR + 30, 0, -AXIS_BACK])
    # Hole mount: local z -> -x (nozzle forward), local y -> +z, local x -> -y; countersink (z = -13) at the holder's front.
    front = place(triangles(front_path), [[0, 0, -1], [-1, 0, 0], [0, 1, 0]], [GUN_FRONT - 13, 0, -AXIS_FRONT])
    block = box(GUN_FRONT - 13 - 18, GUN_FRONT - 13 + 18, -30, 30, RAIL_TOP, -AXIS_FRONT)
    T = np.concatenate([back, front, block])
    write_stl(out_path, T)
    V = T.reshape(-1, 3)
    print(out_path, len(T), 'triangles, bounds', V.min(0).round(1), V.max(0).round(1))


if __name__ == '__main__':
    main(*sys.argv[1:4])
