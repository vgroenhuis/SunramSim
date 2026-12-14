#!/usr/bin/env python3
"""Export the Mamri385 motorized needle end-effector (Motorized_Needle_EndEffector.STEP) for the
simulator, in the flange frame (js/robots/armRobot.js: origin at the centre of the flange face, z along
the J6 axis):
  eeMount.stl   the dovetail mount and the rack housing (one rigid part, fixed to the flange),
  eeRack.stl    the straight rack with the needle clips, at insertion 0 (its rear stop),
  eeNeedle.stl  a simple needle with a diamond (three-facet) point (the real one follows later), in the needle holder frame at insertion 0.

From the model: the mount's bottom face (z = 8 in the STEP frame) rests on the flange face, its 8 holes
at r = 25 mm over those of the J6 ring, the STEP x axis along the flange's x. The needle runs through
the 2.3 mm bore in the housing's post, along +x at y = 0, z = 51 (STEP), leaving the post at x = 30;
the rack (teeth along its underside, the pinion at the housing's centre) carries it forward.
PROVISIONAL: rack travel 100 mm, from 100 mm behind its place in the model (insertion 0: the needle tip
at the bore's exit) to its place in the model (insertion 100), the needle 153 mm long (clips to tip).

Requires the OpenCascade Python bindings:  pip install "cadquery-ocp<7.9" numpy
    python3 tools/export_mamri385_endeffector.py Motorized_Needle_EndEffector.STEP models/mamri385
"""
import sys, os, struct
import numpy as np
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRep import BRep_Tool

STEP_TO_FLANGE = np.array([0.0, 0.0, -8.0])  # the mount's bottom face (STEP z = 8) on the flange face
RACK_TRAVEL = 100.0                           # must match mamri385.js (insertion range, rack offset)
NEEDLE_EXIT = np.array([30.0, 0.0, 51.0]) + STEP_TO_FLANGE  # bore exit: the tip at insertion 0
CLIP_X = -23.0                                # the rack's needle clips (STEP x)
NEEDLE_DIAMETER = 2.1
OWNER = {'Dovetail': 'eeMount', 'Housing': 'eeMount', 'Straight rack': 'eeRack'}


def read_parts(path):
    doc = TDocStd_Document(TCollection_ExtendedString('doc'))
    r = STEPCAFControl_Reader(); r.SetNameMode(True); r.ReadFile(path); r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(l):
        a = TDataStd_Name()
        return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(), a) else '?'
    items = []

    def walk(label, loc):
        ref = TDF_Label()
        if st.IsReference_s(label):
            st.GetReferredShape_s(label, ref); loc = loc.Multiplied(st.GetLocation_s(label)); label = ref
        if st.IsAssembly_s(label):
            ch = TDF_LabelSequence(); st.GetComponents_s(label, ch)
            for i in range(1, ch.Length() + 1): walk(ch.Value(i), loc)
        else:
            items.append((name(label), st.GetShape_s(label).Moved(loc)))
    labels = TDF_LabelSequence(); st.GetFreeShapes(labels)
    for i in range(1, labels.Length() + 1): walk(labels.Value(i), TopLoc_Location())
    return items


def triangles(shape):
    BRepMesh_IncrementalMesh(shape, 0.05, False, 0.3, True)
    out = []
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face_s(ex.Current()); loc = TopLoc_Location(); tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation()
            P = np.array([tri.Node(i).Transformed(tr).Coord() for i in range(1, tri.NbNodes() + 1)])
            rev = f.Orientation() == 1
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                out.append(P[[a - 1, c - 1, b - 1]] if rev else P[[a - 1, b - 1, c - 1]])
        ex.Next()
    return out


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'] = n; rec['v'] = tris
    with open(path, 'wb') as f:
        f.write(b'SunramSim mesh'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


def cylinder_x(x0, x1, r, c, seg=16):
    a = np.linspace(0, 2 * np.pi, seg + 1)
    ring = np.stack([np.zeros_like(a), r * np.cos(a), r * np.sin(a)], 1) + c * [0, 1, 1]
    tris = []
    for k in range(seg):
        A, B = ring[k] + [x0, 0, 0], ring[k + 1] + [x0, 0, 0]
        C, D = ring[k] + [x1, 0, 0], ring[k + 1] + [x1, 0, 0]
        e0, e1 = c * [0, 1, 1] + [x0, 0, 0], c * [0, 1, 1] + [x1, 0, 0]
        tris += [[A, D, B], [A, C, D], [e0, B, A], [e1, C, D]]
    return tris


def needle_x(x0, x_tip, r, c, facet=5.0, seg=48):
    """Closed needle along +x from x0 to a diamond (three-facet trocar) point at x_tip, its axis
    through c (y, z). The three flat facets are `facet` mm long; they meet the shaft in a scalloped
    edge between x_tip - facet and x_tip - facet / 2."""
    a = np.linspace(0, 2 * np.pi, seg + 1)[:-1]                      # seg divisible by 6: ridges on vertices
    th = np.pi / 2 + np.arange(3) * 2 * np.pi / 3                     # facet directions (one facing +z)
    edge = x_tip - facet * np.max(np.cos(a[:, None] - th[None, :]), axis=1)
    yz = np.stack([r * np.cos(a), r * np.sin(a)], 1) + [c[1], c[2]]
    back = np.c_[np.full(seg, x0), yz]
    front = np.c_[edge, yz]
    apex = np.array([x_tip, c[1], c[2]]); bc = np.array([x0, c[1], c[2]])
    tris = []
    for k in range(seg):
        j = (k + 1) % seg
        tris += [[back[k], back[j], front[j]], [back[k], front[j], front[k]], [bc, back[j], back[k]], [apex, front[k], front[j]]]
    return tris


def main(step, out):
    bodies = {'eeMount': [], 'eeRack': []}
    for nm, shape in read_parts(step):
        owner = next((v for k, v in OWNER.items() if k in nm), None)
        if owner is None:
            sys.exit(f'unknown part {nm}')
        tris = np.array(triangles(shape)) + STEP_TO_FLANGE
        if owner == 'eeRack':
            tris = tris - [RACK_TRAVEL, 0, 0]  # stored at insertion 0: the rack's rear stop
        bodies[owner].append(tris)
    for b, parts in bodies.items():
        tris = np.concatenate(parts)
        write_stl(os.path.join(out, b + '.stl'), tris)
        print(f'{b:9s} {len(tris):6d} triangles  {tris.reshape(-1, 3).min(0).round(1)} .. {tris.reshape(-1, 3).max(0).round(1)}')
    tip = NEEDLE_EXIT
    needle = needle_x(CLIP_X - RACK_TRAVEL, tip[0], NEEDLE_DIAMETER / 2, tip)
    write_stl(os.path.join(out, 'eeNeedle.stl'), needle)
    print(f'eeNeedle  {len(needle):6d} triangles, {tip[0] - CLIP_X + RACK_TRAVEL:.0f} mm, tip at {tip}')


if __name__ == '__main__':
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
