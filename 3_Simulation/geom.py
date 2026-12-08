import numpy as np, trimesh, glob, os
from scipy.spatial import HalfspaceIntersection
M = 0.001  # pybullet convex-mesh collision margin (m), measured

def shrink(part_m, margin=M):
    """Offset every face plane of a convex mesh (metres) inward by margin -> vertices."""
    h = part_m.convex_hull
    n = h.face_normals; d = -(n * h.triangles[:, 0]).sum(1)   # n.x + d <= 0 inside
    planes = np.unique(np.round(np.c_[n, d], 9), axis=0)
    planes[:, 3] += margin
    interior = h.centroid
    hs = HalfspaceIntersection(planes, interior)
    return trimesh.convex.convex_hull(hs.intersections)

def load_parts(folder):
    out = []
    for f in sorted(glob.glob(os.path.join(folder, '*.stl'))):
        name = os.path.basename(f)[:-4]
        m = trimesh.load(f); m.apply_scale(0.001)
        for i, prt in enumerate(m.split(only_watertight=False)):
            convex = abs(prt.volume) > 0.995 * prt.convex_hull.volume
            out.append((name, i, prt, convex))
    return out
