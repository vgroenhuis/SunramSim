#!/usr/bin/env python3
"""Export the Mamri385 arm's STL parts for the simulator, each in its own link frame (see
js/robots/armRobot.js): base, j1 ... j6 and the needle guide (Needle.STL -> guide.stl), plus a
simple needle with a diamond (three-facet) point (needle.stl, along +z in the holder frame).

stl_offsets.json gives, per part, the translation (and rotation, XYZ Euler in degrees) that puts the
STL in its link frame: the origin on the joint axes at the centre of each housing. CORRECTION below
adds what the meshes themselves show (circle fits of the bearing seats and bores, and the faces that
rest on each other), so that every frame lies exactly on its joint axes:
  J1, J3 (and J2, whose pivots match theirs): the y axis bores are 0.35 mm above the given origin.
  J4: its lower end is the pedestal's design shifted by 55.71 mm, which puts the elbow centre 5.71 mm
      below the given origin; measured from there the wrist pivot is 150.00 mm up the forearm.
  J5, J6, guide: their z axis lies 0.3 mm off in x and y.

    python3 tools/export_mamri385_meshes.py <dir with Base.STL, J1.STL ... Needle.STL> stl_offsets.json models/mamri385

Files in the input directory may carry a prefix (e.g. 1a2b3c4d-J1.STL): the part name is matched at
the end of the file name, ignoring case. Requires numpy and trimesh.
"""
import sys, os, json, struct
import numpy as np
import trimesh

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_mamri385_endeffector import needle_x  # noqa: E402  (diamond-tipped needle)

CORRECTION = {
    'J1': [0, 0, -0.35], 'J2': [0, 0, -0.35], 'J3': [0, 0, -0.35],
    'J4': [0, 0, 5.71],
    'J5': [-0.32, -0.35, 0], 'J6': [-0.30, -0.30, 0], 'Needle': [-0.30, -0.30, 0],
}

# Needle in the holder frame: along +z, tip at the guide tube's end at zero insertion.
NEEDLE_TIP = 34.5   # must match mamri385.js needle.origin
NEEDLE_LENGTH = 150.0
NEEDLE_DIAMETER = 2.1
HUB = (20.0, 6.0)     # length and diameter of the hub at the needle's back


def rot_xyz(deg):
    a, b, c = np.radians(deg)
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    rz = np.array([[np.cos(c), -np.sin(c), 0], [np.sin(c), np.cos(c), 0], [0, 0, 1]])
    return rz @ ry @ rx


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    with open(path, 'wb') as f:
        f.write(b'SunramSim Mamri385'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        rec = np.zeros(len(tris), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
        rec['n'] = n
        rec['v'] = tris
        f.write(rec.tobytes())


def cylinder_x(x0, x1, r, seg=16):
    """Closed cylinder along x from x0 to x1."""
    a = np.linspace(0, 2 * np.pi, seg + 1)
    ring = np.stack([np.zeros_like(a), r * np.cos(a), r * np.sin(a)], 1)
    tris = []
    for k in range(seg):
        p0, p1 = ring[k], ring[k + 1]
        A, B = p0 + [x0, 0, 0], p1 + [x0, 0, 0]
        C, D = p0 + [x1, 0, 0], p1 + [x1, 0, 0]
        tris += [[A, D, B], [A, C, D], [[x0, 0, 0], B, A], [[x1, 0, 0], C, D]]
    return tris


def main(src, offsets, out):
    os.makedirs(out, exist_ok=True)
    files = os.listdir(src)
    for link in json.load(open(offsets))['links']:
        name = link['name']
        f = [x for x in files if x.lower().endswith(name.lower() + '.stl')
             and not x.lower().endswith('_' + name.lower() + '.stl')]
        if len(f) != 1:
            sys.exit(f'{name}: expected one STL file, found {f}')
        m = trimesh.load(os.path.join(src, f[0]))
        R = rot_xyz(link.get('rotate_deg', [0, 0, 0]))
        tris = m.triangles @ R.T + np.array(link['translate']) + np.array(CORRECTION.get(name, [0, 0, 0]))
        dst = 'guide' if name == 'Needle' else name.lower()
        write_stl(os.path.join(out, dst + '.stl'), tris)
        lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        print(f'{dst:7s} {len(tris):6d} triangles  {np.round(lo, 1)} .. {np.round(hi, 1)}')
    tip, L = NEEDLE_TIP, NEEDLE_LENGTH
    needle = needle_x(tip - L, tip, NEEDLE_DIAMETER / 2, np.zeros(3)) + cylinder_x(tip - L, tip - L + HUB[0], HUB[1] / 2)
    needle = np.asarray(needle)[:, :, [1, 2, 0]]  # along x -> along z (a rotation: keeps the winding)
    write_stl(os.path.join(out, 'needle.stl'), needle)
    print(f'needle  {len(needle):6d} triangles')


if __name__ == '__main__':
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    main(*sys.argv[1:])
