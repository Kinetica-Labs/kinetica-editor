"""The DEPZ logotype as an OBJ block: the contours traced from the reference picture (logo_ref.png, traced into logo_polys.json: flat letters, units of the
glyph height, aspect 5.34) become flat extruded letters on a device's front face (+x), reading along +y with +z up. build.py puts the block into each model."""
import math

DEPTH = 0.0004                                            # the letters are 0.4 mm deep, set 0.1 mm into the face: they stand 0.3 mm proud


def area(p):
    return 0.5 * sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))


def ear_clip(p):
    """Triangles (index triples) of a simple counter-clockwise polygon."""
    idx = list(range(len(p))); tri = []
    cross = lambda a, b, c: (p[b][0] - p[a][0]) * (p[c][1] - p[a][1]) - (p[b][1] - p[a][1]) * (p[c][0] - p[a][0])
    inside = lambda a, b, c, q: cross(a, b, q) >= -1e-12 and cross(b, c, q) >= -1e-12 and cross(c, a, q) >= -1e-12
    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            a, b, c = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            if cross(a, b, c) <= 1e-12: continue            # reflex or flat corner: not an ear
            if any(inside(a, b, c, j) for j in idx if j not in (a, b, c) and p[j] not in (p[a], p[b], p[c])): continue
            tri.append((a, b, c)); idx.remove(b); break
        else:
            raise RuntimeError("ear clipping stuck")
    tri.append(tuple(idx)); return tri


def logo_block(bbox, v0, vn0, vt0, polys):
    """The 'o DEPZ' block of an OBJ: vertices, normals, one uv, faces. bbox = (xmin,xmax,ymin,ymax,zmin,zmax): x0 is the face, the width and centre are the place."""
    x0, _, y0, y1, z0, z1 = bbox
    width = y1 - y0; cy, cz = (y0 + y1) / 2, (z0 + z1) / 2
    cont = [c["pts"] for c in polys["contours"]]
    umin = min(p[0] for c in cont for p in c); umax = max(p[0] for c in cont for p in c)
    vmin = min(p[1] for c in cont for p in c); vmax = max(p[1] for c in cont for p in c)
    k = width / (umax - umin)                                # one scale for both axes: the logo's own proportions
    xf = x0 + DEPTH
    place = lambda u, v: (cy + (u - (umin + umax) / 2) * k, cz + (v - (vmin + vmax) / 2) * k)
    V, N, F = [], [(1, 0, 0)], []                           # normal 1: the front face
    for c in cont:
        c = c if area(c) > 0 else c[::-1]                    # counter-clockwise seen from +x (u right, v up)
        P = [place(*q) for q in c]
        base = len(V)
        for (y, z) in P: V.append((xf, y, z))                # front ring
        for (y, z) in P: V.append((x0, y, z))                # back ring
        for a, b, d in ear_clip([list(q) for q in P]): F.append([(base + a, 1), (base + b, 1), (base + d, 1)])
        n = len(P)
        for i in range(n):
            j = (i + 1) % n; dy, dz = P[j][0] - P[i][0], P[j][1] - P[i][1]; L = math.hypot(dy, dz) or 1
            N.append((0, dz / L, -dy / L)); ni = len(N)       # outward normal: right of the edge direction in (y, z)
            F.append([(base + i, ni), (base + n + i, ni), (base + n + j, ni), (base + j, ni)])
    out = ["o DEPZ"]
    out += ["v %.6f %.6f %.6f" % q for q in V] + ["vn %.6f %.6f %.6f" % q for q in N] + ["vt 0.000000 0.000000"]
    out += ["s off", "usemtl print"]
    out += ["f " + " ".join("%d/%d/%d" % (v0 + vi + 1, vt0 + 1, vn0 + ni) for vi, ni in f) for f in F]
    return out, len(V), len(F)
