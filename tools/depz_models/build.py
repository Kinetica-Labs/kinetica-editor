"""DEPZ devices' real CAD as editor models: step2obj.py turns a STEP file into an OBJ (one object a solid, the CAD's own colours), this turns that OBJ into a model.
   python3 build.py varius|minima|imu|tof <converted.obj> <out dir>      -> depz-varius / depz-minima (and depz-minima-wrist) / depz-imu-bno086 / depz-tof-tmf8829 .obj and .mtl
Every model has the DEPZ axes: long side y, front +x, up z, units metres. The CAD says what a device is; what it lacks is added here: the logotype on the front
(logo.py), the lens rings and glass of the Minima, the Minima's back cover; the materials are ours (the STEP colours are only grey and white)."""
import math, os, re, sys, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from logo import logo_block, ear_clip

HERE = os.path.dirname(os.path.abspath(__file__))
PRINT = (20, "0.93 0.91 0.84", "0.08 0.08 0.08", 2)                               # the cream of the lettering
GLASS = (900, "0.010 0.014 0.040", "0.9 0.9 0.9", 3)                              # (Ns, Kd, Ks, illum)
MTL = {
    "varius": {"housing": (12, "0.022 0.022 0.025", "0.05 0.05 0.05", 2), "lid": (12, "0.030 0.030 0.034", "0.05 0.05 0.05", 2), "holder": (300, "0.78 0.78 0.80", "0.6 0.6 0.6", 2),
               "barrel": (60, "0.012 0.012 0.014", "0.3 0.3 0.3", 2), "glass": GLASS, "print": PRINT},
    "minima": {"housing": (90, "0.020 0.020 0.023", "0.40 0.40 0.40", 2), "barrel": (60, "0.050 0.050 0.055", "0.3 0.3 0.3", 2), "ring": (160, "0.24 0.24 0.26", "0.7 0.7 0.7", 2),
               "lens": (1800, "0.012 0.016 0.055", "1.0 1.0 1.0", 3), "glass": GLASS, "print": PRINT},
}


NAMES = {"c7f7f7f": "metal", "ca4a291": "tin", "c373737": "dark", "cb48035": "copper", "c6a7149": "board", "c0f0f0f": "black", "c96a2da": "blue"}   # the CAD's colours by what they are


def read_cad(path):
    """(vertices, {solid number: (triangles, material)}) of step2obj's OBJ."""
    V, solids, cur = [], {}, None
    for l in open(path):
        if l.startswith("v "): V.append(tuple(map(float, l.split()[1:4])))
        elif l.startswith("o "): cur = int(re.match(r"o solid1_(\d+)", l).group(1)); solids[cur] = [[], None]
        elif l.startswith("usemtl "): solids[cur][1] = l.split()[1]
        elif l.startswith("f ") and cur is not None: solids[cur][0].append(tuple(int(t) - 1 for t in l.split()[1:4]))
    return V, {k: (t, m) for k, (t, m) in solids.items()}


class Obj:
    """An OBJ being written: vertices and faces by global index, lines in the order they come."""
    def __init__(self, mtl): self.lines = ["mtllib " + mtl]; self.nv = 0
    def v(self, x, y, z): self.lines.append("v %.6f %.6f %.6f" % (x, y, z)); self.nv += 1; return self.nv
    def f(self, a, b, c): self.lines.append("f %d %d %d" % (a, b, c))
    def head(self, name, mat=None): self.lines += ["o " + name] + (["usemtl " + mat] if mat else [])
    def use(self, mat): self.lines.append("usemtl " + mat)
    def solid(self, name, mat, V, tris, flip=False):
        used = sorted({i for t in tris for i in t}); at = {i: n for n, i in enumerate(used)}; base = self.nv
        self.head(name); [self.v(*V[i]) for i in used]; self.use(mat)
        [self.f(*(base + at[i] + 1 for i in ((a, c, b) if flip else (a, b, c)))) for a, b, c in tris]
    def logo(self, bbox, polys):
        count = lambda t: sum(1 for l in self.lines if l.startswith(t + " "))
        block, nv, nf = logo_block(bbox, count("v"), 0, count("vt"), polys); self.lines += block; return nv, nf


def write(obj, name, outdir, mtl_lines=None):
    open(os.path.join(outdir, name + ".obj"), "w").write("\n".join(obj.lines) + "\n")
    if mtl_lines: open(os.path.join(outdir, name + ".mtl"), "w").write("\n".join(mtl_lines) + "\n")


def poly_stroke(a, b, w):
    """A line from a to b, w wide, as a counter-clockwise polygon in the (y, z) plane."""
    dy, dz = b[0] - a[0], b[1] - a[1]; n = math.hypot(dy, dz); ny, nz = -dz / n * w / 2, dy / n * w / 2
    return [(a[0] - ny, a[1] - nz), (b[0] - ny, b[1] - nz), (b[0] + ny, b[1] + nz), (a[0] + ny, a[1] + nz)]


def axes_mark(oy, oz, L=0.0046, w=0.0003):
    """The axes mark X, Y, Z of the IMU's lid, in the lid plane (y right, z up) from the origin (oy, oz): arrows with heads and the three letters, as flat polygons."""
    polys, u = [], 0.0009
    def arrow(dy, dz, ln):
        tip = (oy + dy * ln, oz + dz * ln); polys.append(poly_stroke((oy, oz), tip, w)); h = 0.0009
        for sgn in (-1, 1): polys.append(poly_stroke(tip, (tip[0] - h * (dy * 0.87 - sgn * dz * 0.5), tip[1] - h * (dz * 0.87 + sgn * dy * 0.5)), w))
    arrow(0, 1, L); arrow(1, 0, L * 1.05); arrow(-0.62, -0.78, L * 0.78)           # Z up, X right, Y down-left
    z0 = (oy + 0.15 * u, oz + L + 1.4 * u); x0 = (oy + L * 1.05 + 1.6 * u, oz); y0 = (oy - 0.62 * L * 0.78 - 1.5 * u, oz - 0.78 * L * 0.78 - 1.1 * u)
    for a_, b_ in (((z0[0] - .5 * u, z0[1] + u), (z0[0] + .5 * u, z0[1] + u)), ((z0[0] + .5 * u, z0[1] + u), (z0[0] - .5 * u, z0[1] - u)), ((z0[0] - .5 * u, z0[1] - u), (z0[0] + .5 * u, z0[1] - u)),
                   ((x0[0] - .6 * u, x0[1] + u), (x0[0] + .6 * u, x0[1] - u)), ((x0[0] - .6 * u, x0[1] - u), (x0[0] + .6 * u, x0[1] + u)),
                   ((y0[0] - .6 * u, y0[1] + u), (y0[0], y0[1])), ((y0[0] + .6 * u, y0[1] + u), (y0[0], y0[1])), ((y0[0], y0[1]), (y0[0], y0[1] - u))):
        polys.append(poly_stroke(a_, b_, w))
    return polys


def decal(obj, name, mat, polys, x):
    """Flat polygons (counter-clockwise in the y, z plane) lying on a face at x, looking +x."""
    obj.head(name, mat)
    for P in polys:
        base = obj.nv; [obj.v(x, y, z) for y, z in P]
        [obj.f(base + a + 1, base + b + 1, base + c + 1) for a, b, c in ear_clip([list(q) for q in P])]


def disc(cy, cz, r, seg=32):
    return [(cy + r * math.cos(2 * math.pi * k / seg), cz + r * math.sin(2 * math.pi * k / seg)) for k in range(seg)]


def mtl_text(table):
    return [l for n, (ns, kd, ks, il) in table.items() for l in ("newmtl " + n, "Ns %s" % ns, "Kd " + kd, "Ks " + ks, "illum %d" % il)]


def varius(src, outdir, polys):
    """The housing, its lid and the lens stack; the CAD has one stack, the other is its mirror. The CAD's front is -z: x = -z, centred on the housing."""
    V, S = read_cad(src); CX = 0.0115
    conv = lambda p, mir: (-p[2] - CX, -p[1] if mir else p[1], p[0])
    obj = Obj("depz-varius.mtl")
    for k, mat in {1: "housing", 8: "lid", 5: "holder", 6: "barrel", 7: "glass"}.items():
        obj.solid("s%d_%s" % (k, mat), mat, [conv(p, False) for p in V], S[k][0])
        if k in (5, 6, 7): obj.solid("s%d_%s_mirror" % (k, mat), mat, [conv(p, True) for p in V], S[k][0], flip=True)
    front = 0.0231 - CX
    obj.logo((front - 0.0001, front + 0.0004, -0.023, 0.023, -0.0043, 0.0043), polys)
    write(obj, "depz-varius", outdir, mtl_text(MTL["varius"]))


def lens(obj, cy, front, seg=64):
    """What the CAD leaves out of a lens seen from the front: a light ring round the opening and a domed glass in it."""
    obj.head("lens_%s" % ("L" if cy < 0 else "R")); obj.use("ring")
    xy = lambda r, k: (cy + r * math.cos(2 * math.pi * k / seg), r * math.sin(2 * math.pi * k / seg))
    O = [obj.v(front + 0.00008, *xy(0.0041, k)) for k in range(seg)]                  # the ring: 2.6 .. 4.1 mm, 0.08 mm proud of the front face
    I = [obj.v(front + 0.00008, *xy(0.0026, k)) for k in range(seg)]
    for k in range(seg): k2 = (k + 1) % seg; obj.f(O[k], O[k2], I[k2]); obj.f(O[k], I[k2], I[k])
    a, h, rings = 0.0028, 0.0006, 10                                              # the glass: a spherical cap, base radius 2.8 mm, 0.6 mm above its base plane
    R = (a * a + h * h) / (2 * h); cap = lambda r: front - 0.0002 + math.sqrt(R * R - r * r) - math.sqrt(R * R - a * a)
    obj.use("lens"); apex = obj.v(cap(0.0), cy, 0.0); prev = None
    for j in range(1, rings + 1):
        r = a * j / rings; cur = [obj.v(cap(r), *xy(r, k)) for k in range(seg)]
        for k in range(seg):
            k2 = (k + 1) % seg
            if prev is None: obj.f(apex, cur[k], cur[k2])
            else: obj.f(prev[k], cur[k], cur[k2]); obj.f(prev[k], cur[k2], prev[k2])
        prev = cur


def rounded(hy, hz, r, seg=12):
    return [(cy + r * math.cos(math.radians(a0 + 90 * k / seg)), cz + r * math.sin(math.radians(a0 + 90 * k / seg)))
            for cy, cz, a0 in ((hy - r, hz - r, 0), (-hy + r, hz - r, 90), (-hy + r, -hz + r, 180), (hy - r, -hz + r, 270)) for k in range(seg + 1)]


def minima(src, outdir, polys, wrist=False):
    """The CAD (QQSJ-1306) is the front shell: the lens openings are in its +x face, the USB socket and the two M3 holes in its bottom (-z): the face a camera is
    screwed down by, as it stands on a table. wrist: the body turned 180 degrees about the viewing axis, for a scene that screws the camera to an arm by that face
    (the arm's side is then +z); the lettering and the lens decals stay upright, only the body turns. The back cover is a separate part: a plate closes it."""
    V, S = read_cad(src)
    if wrist: V = [(x, -y, -z) for x, y, z in V]
    obj = Obj("depz-minima.mtl")
    for k, mat in {5: "housing", 3: "barrel", 4: "barrel", 7: "glass", 8: "glass", 9: "glass", 10: "glass"}.items(): obj.solid("s%d_%s" % (k, mat), mat, V, S[k][0])
    for cy in (-0.03065, 0.03065): lens(obj, cy, 0.0095)
    cap = rounded(0.0405, 0.0100, 0.0035); base = obj.nv                           # 0.1 mm inside the rim plane (x = -7 mm); the face looks to -x
    obj.head("back_cover", "housing"); [obj.v(-0.0069, y, z) for y, z in cap]
    [obj.f(base + a + 1, base + c + 1, base + b + 1) for a, b, c in ear_clip([list(q) for q in cap])]
    obj.logo((0.0094, 0.0099, -0.018, 0.018, -0.0034, 0.0034), polys)             # 36 mm wide between the lenses
    write(obj, "depz-minima-wrist" if wrist else "depz-minima", outdir, None if wrist else mtl_text(MTL["minima"]))


def sensor(src, name, outdir, polys, lid=False):
    """A board in its case (IMU BNO086, ToF TMF8829): the case, its lid, the board and the parts over 2.5 mm. The IMU looks nowhere, so its front +x is its lid (the CAD's -y):
    the product's face, with the four screws, the axes mark and the lettering. The ToF's front +x is the CAD's open face (+y, where it looks), turned 180 degrees about the viewing axis
    so that its window is above the lettering. Left out: pins and passives (invisible at film scale) and the sheets of no thickness (silkscreen) that would flicker against the board."""
    V, S = read_cad(src); order = sorted(S); case_lid = set(order[:2]); board = max(S, key=lambda k: len(S[k][0]))
    conv = (lambda p: (-p[1], p[0], p[2])) if lid else (lambda p: (p[1], p[0], -p[2])); Vc = [conv(p) for p in V]; obj = Obj(name + ".mtl"); used = set()
    for k in order:
        idx = sorted({i for t in S[k][0] for i in t}); ex = [max(V[i][a] for i in idx) - min(V[i][a] for i in idx) for a in range(3)]
        if min(ex) < 0.00005 or (max(ex) < 0.0025 and k not in case_lid and k != board): continue
        mat = "case" if k in case_lid else S[k][1]; used.add(mat); obj.solid("solid1_%d" % k, NAMES.get(mat, mat), Vc, S[k][0])
    if lid:                                                                         # the lid's face (33.4 x 27.4 mm): four screw holes, the axes mark, the lettering a little below the middle
        x, W, H = 0.00905, 0.0334, 0.0274
        decal(obj, "screws", "hole", [disc((fx - 0.5) * W, (0.5 - fy) * H, 0.00085) for fx, fy in ((0.087, 0.106), (0.913, 0.106), (0.087, 0.894), (0.913, 0.894))], x + 0.00002)
        decal(obj, "axes", "print", axes_mark(-0.5 * W + 0.19 * W, 0.5 * H - 0.31 * H), x + 0.00003)
        obj.logo((x - 0.0001, x + 0.0004, -0.0085, 0.0085, -0.0032, 0.0), polys)    # 17 mm wide
    else:
        obj.logo((0.0015 - 0.0001, 0.0015 + 0.0004, -0.009, 0.009, -0.0137, -0.0103), polys)   # on the case's front face below the window
    blocks, cur = {}, None                                                        # the CAD's colours (the converter's MTL), the case ours
    for l in open(os.path.splitext(src)[0] + ".mtl"):
        if l.startswith("newmtl "): cur = l.split()[1]; blocks[cur] = []
        elif cur and l.strip(): blocks[cur].append(l.rstrip())
    mtl = ["newmtl case", "Ns 40", "Kd 0.030 0.030 0.034", "Ks 0.25 0.25 0.25", "illum 2", "newmtl print", "Ns 20", "Kd 0.93 0.91 0.84", "Ks 0.08 0.08 0.08", "illum 2"]
    if lid: mtl += ["newmtl hole", "Ns 300", "Kd 0.004 0.004 0.005", "Ks 0.4 0.4 0.4", "illum 2"]
    for m in sorted(used - {"case"}, key=lambda m: NAMES.get(m, m)): mtl += ["newmtl " + NAMES.get(m, m)] + blocks.get(m, ["Kd 0.5 0.5 0.5"]) + ["illum 2"]
    write(obj, name, outdir, mtl)


if __name__ == "__main__":
    what, src, outdir = sys.argv[1:4]
    polys = json.load(open(os.path.join(HERE, "logo_polys.json")))
    {"varius": lambda: varius(src, outdir, polys), "minima": lambda: (minima(src, outdir, polys), minima(src, outdir, polys, wrist=True)),
     "imu": lambda: sensor(src, "depz-imu-bno086", outdir, polys, lid=True), "tof": lambda: sensor(src, "depz-tof-tmf8829", outdir, polys)}[what]()
    print("built", what)
