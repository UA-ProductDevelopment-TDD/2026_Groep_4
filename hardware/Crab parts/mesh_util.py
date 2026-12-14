"""Tessellate a CadQuery shape into a clean trimesh."""
import numpy as np
import trimesh


def to_mesh(shape, tol=0.03):
    shape = shape.val() if hasattr(shape, 'val') else shape
    v, f = shape.tessellate(tol, 0.2)
    m = trimesh.Trimesh(np.array([x.toTuple() for x in v]), np.array(f), process=True)
    m.merge_vertices(digits_vertex=4)
    m.update_faces(m.nondegenerate_faces(height=1e-6))
    m.remove_unreferenced_vertices()
    trimesh.repair.fill_holes(m)
    trimesh.repair.fix_normals(m)
    return m
