#!/usr/bin/env python3
"""Export the Mamri457 meshes for the simulator (models/mamri457/), in their link frames
(js/robots/arm5Robot.js):
  base.stl, link1.stl, link2.stl, link3.stl, flange.stl  from the MamriSTL repository (Base.STL,
      Link1.STL, ...), already in their link frames: Base on the shoulder axis, each link's z axis
      along the link with its joint axis along y at the origin, the flange about its z axis;
  ttHousing.stl, ttRing.stl  the turntable's fixed parts (lower housing with the ring gear and feet,
      top ring with the mounting lugs), in the robot base frame;
  ttDisc.stl, ttMotor.stl, ttGear.stl  its turning parts (the disc, the RC-38 motor and its
      reduction gear and plate), in the J1 frame (= the base frame at zero yaw).

From MamriGearedTurntable.STEP (y up, the turntable's axis along y through x = z = 0, its feet on
y = 0): robot = (z, x, y) in STEP coordinates. The arm's base plate sits on the disc turned 90° so
that its bolt holes meet the disc's 25 mm grid and it clears the motor; with the arm's tilt direction
as the robot's +x, the motor is on the robot's +y side.

Requires trimesh and the OpenCascade Python bindings:  pip install trimesh "cadquery-ocp<7.9" numpy
    python3 tools/export_mamri457_meshes.py path/to/MamriSTL MamriGearedTurntable.STEP models/mamri457
"""
import os, sys
import numpy as np
import trimesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_mamri385_endeffector import read_parts, triangles, write_stl  # noqa: E402

LINKS = {'Base': 'base', 'Link1': 'link1', 'Link2': 'link2', 'Link3': 'link3', 'Flange': 'flange'}
GEAR_SOLIDS = {14, 15, 16}  # the motor part's yellow plate and reduction gears (photo)


def step_to_robot(tris):
    t = np.asarray(tris)
    return t[..., [2, 0, 1]]  # (x, y, z) STEP -> (z, x, y): a rotation, y up -> z up


def solids(shape):
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    while ex.More():
        b = Bnd_Box(); BRepBndLib.Add_s(ex.Current(), b)
        yield ex.Current(), np.array(b.CornerMin().Coord()), np.array(b.CornerMax().Coord())
        ex.Next()


def main(stl_dir, step, out):
    os.makedirs(out, exist_ok=True)
    for src, dst in LINKS.items():
        m = trimesh.load(os.path.join(stl_dir, src + '.STL'))
        write_stl(os.path.join(out, dst + '.stl'), m.triangles)
        print(f'{dst:9s} {len(m.faces):6d} triangles  {m.bounds[0].round(1)} .. {m.bounds[1].round(1)}')
    bodies = {k: [] for k in ('ttHousing', 'ttRing', 'ttDisc', 'ttMotor', 'ttGear')}
    for nm, shape in read_parts(step):
        for k, (s, lo, hi) in enumerate(solids(shape)):
            if 'RC-38' in nm:
                owner = 'ttGear' if k in GEAR_SOLIDS else 'ttMotor'
            elif hi[0] - lo[0] > 150 and lo[1] > 5:
                owner = 'ttDisc' if hi[0] < 100 else 'ttRing'
            else:
                owner = 'ttHousing'  # the lower housing, its feet and the axle pin
            bodies[owner].append(step_to_robot(triangles(s)))
    for b, parts in bodies.items():
        tris = np.concatenate(parts)
        write_stl(os.path.join(out, b + '.stl'), tris)
        print(f'{b:9s} {len(tris):6d} triangles  {tris.reshape(-1, 3).min(0).round(1)} .. {tris.reshape(-1, 3).max(0).round(1)}')


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
