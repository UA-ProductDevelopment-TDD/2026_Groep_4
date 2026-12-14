"""Crab shell = Bittle's original back cover (same shape, same snap legs: clicks on and off like the cover), smooth
(the logo filled in), with two
eyes on top toward the crab's front (dog's left, -x), and a flat contact strip for printing at 45 degrees.

    python build_cover_shell.py <cover.obj> <out folder>

Writes (mm):
  crab_shell.stl          as on the robot (cover frame), eyes and pupils included: one part
  crab_shell_45.stl       the same, turned 45 degrees and standing on its flat strip: ready to slice
  crab_shell_pupils.stl / crab_shell_pupils_45.stl   only the pupils, same place: load as a second part to colour white
  sim_shell.stl, sim_eyes.stl, sim_pupils.stl         for the simulator (metres, cover-link frame)
"""
import sys
from pathlib import Path
import numpy as np
import trimesh

COVER_SCALE = 100.0                   # cover.obj units -> mm (the URDF uses scale 0.1 -> m)
# eyes: plain ellipsoids, half sizes (x toward the crab's front, y, z), sunk into the top a little
EYE_R = (4.8, 4.6, 6.4)
EYE_DY = 9.5                          # each eye this far from the middle of the cover (symmetric)
EYE_IN = 17.0                         # eye centre this far from the middle toward the crab's front (-x)
EYE_SINK = 2.2
# pupils: two small balls per eye on the front (-x) of the eyeball, a big one and a small highlight
PUPILS = ((1.55, 0.0, 1.6), (0.85, 1.1, -1.4))     # (radius, sideways offset (+ = toward the middle), height offset)
PUPIL_OUT = 0.45                      # how far a pupil ball sticks out of the eye (share of its radius)
# flat contact strip for printing at 45 degrees: cut off the bottom outer edge of the +x snap leg (dog's right)
CHAMFER_DEPTH = 1.0                   # mm into the edge -> a strip about 1.4 mm wide along the whole leg


def cover(path):
    m = trimesh.load(path, force='mesh', process=True)
    m.apply_scale(COVER_SCALE)
    m.merge_vertices()
    m = max(m.split(only_watertight=False), key=lambda q: len(q.faces))   # drop 4 stray slivers
    trimesh.repair.fix_winding(m)
    trimesh.repair.fix_normals(m)
    if m.volume < 0:
        m.invert()
    # no details but the eyes: fill the engraved logo on the flat top (0.35 mm deep) up to the top surface
    top = 9.898                                           # flat top of the cover, mm
    fill = trimesh.creation.box(bounds=[[-18., -5., top - .9], [18., 8., top - 1e-3]])
    return trimesh.boolean.union([m, fill], engine='manifold')


def top_z(m, x, y):
    """Height of the cover's top surface at (x, y)."""
    hit, _, _ = m.ray.intersects_location([[x, y, 100.]], [[0, 0, -1.]])
    return float(hit[:, 2].max())


def ellipsoid(c, r, sub=4):
    s = trimesh.creation.icosphere(subdivisions=sub)
    s.apply_scale(r)
    s.apply_translation(c)
    return s


def build(cover_path, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    shell = cover(cover_path)
    lo, hi = shell.bounds
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2               # middle of the cover
    eyes, pupils = [], []
    for side in (-1, 1):
        x, y = cx - EYE_IN, cy + side * EYE_DY
        z = top_z(shell, x, y) - EYE_SINK + EYE_R[2]
        eyes.append(ellipsoid((x, y, z), EYE_R))
        for r, dy, dz in PUPILS:
            py, pz = y - side * dy, z + dz                              # highlights mirror each other
            # point on the eyeball's front (-x) at that height and sideways offset
            u = 1 - ((py - y) / EYE_R[1]) ** 2 - ((pz - z) / EYE_R[2]) ** 2
            px = x - EYE_R[0] * np.sqrt(max(u, 0.))
            pupils.append(ellipsoid((px + r * (1 - PUPIL_OUT) * 0.9, py, pz), (r, r, r), sub=3))
    body = trimesh.boolean.union([shell] + eyes, engine='manifold')
    pupil = trimesh.boolean.union(pupils, engine='manifold')
    whole = trimesh.boolean.union([body, pupil], engine='manifold')
    # 45 degree contact strip: plane with normal (1, 0, -1)/sqrt 2 (down and toward +x)
    n = np.array([1., 0., -1.]) / np.sqrt(2)
    far = (whole.vertices @ n).max()
    cut = far - CHAMFER_DEPTH
    keep = trimesh.creation.box(extents=[400, 400, 400])
    keep.apply_translation([0, 0, -200])                               # half space z < 0 ...
    rot = trimesh.geometry.align_vectors([0, 0, 1], n)                 # ... turned so its face has normal n
    keep.apply_transform(rot)
    keep.apply_translation(n * cut)
    whole = trimesh.boolean.intersection([whole, keep], engine='manifold')
    body = trimesh.boolean.intersection([shell, keep], engine='manifold')   # simulator: shell without eyes
    strip = whole.vertices[np.abs(whole.vertices @ n - cut) < 1e-3]
    # print pose: flat strip on the bed (turn n to -z), standing on z = 0
    down = trimesh.geometry.align_vectors(n, [0, 0, -1])
    def printed(mesh):
        m = mesh.copy(); m.apply_transform(down); return m
    w45 = printed(whole)
    shift = [-(w45.bounds[0][0] + w45.bounds[1][0]) / 2, -(w45.bounds[0][1] + w45.bounds[1][1]) / 2, -w45.bounds[0][2]]
    w45.apply_translation(shift)
    p45 = printed(pupil); p45.apply_translation(shift)
    whole.export(out / 'crab_shell.stl')
    w45.export(out / 'crab_shell_45.stl')
    pupil.export(out / 'crab_shell_pupils.stl')
    p45.export(out / 'crab_shell_pupils_45.stl')
    # simulator meshes: cover-link frame in metres (the cover mesh's own frame)
    for mesh, name in ((body, 'sim_shell'), (trimesh.util.concatenate(eyes), 'sim_eyes'), (pupil, 'sim_pupils')):
        m = mesh.copy(); m.apply_scale(.001); m.export(out / f'{name}.stl')
    if len(strip):
        sp = strip @ np.array([[0, 1, 0]]).T
        print(f'contact strip: {sp.max() - sp.min():.0f} mm long')
    print('watertight', whole.is_watertight, 'volume', round(whole.volume / 1000, 2), 'cm3',
          'size on robot', np.round(whole.extents, 1), 'print size', np.round(w45.extents, 1))
    print('eyes at x', round(cx - EYE_IN, 1), 'y', [round(cy - EYE_DY, 1), round(cy + EYE_DY, 1)], 'middle', round(cx, 2), round(cy, 2))


if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2])
