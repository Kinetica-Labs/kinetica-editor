"""Collada (.dae): a model's triangles as an OBJ the editor reads - the visual meshes of most ROS robots (Husky,
TurtleBot, UR) are Collada. It comes with the editor (plugins/io_formats): urdf.py reads a link's .dae through it, and
«Файл → Импорт…» or ``ed.io_formats_collada_load(path=...)`` brings one as a shape.

What it reads, with the standard library only: <triangles>, <polylist> and <polygons> (a polygon as a fan) of every
<instance_geometry> the scene's node tree places - <matrix>, <translate>, <rotate>, <scale>, <instance_node> - in
<unit meter> and turned by <up_axis> as RViz and Gazebo turn it: the result stands z up, the frame of a URDF link
(``up="y"`` gives the editor's y up instead). A triangle's colour: its material's diffuse, tinted by its corners' COLOR when the mesh has
them; textures are not read - the diffuse colour stands. Lines and points are skipped.

The OBJ (and its .mtl) is written once into the program's data - <user data>/Kinetica/Kinetica/collada, not a cache: a
scene names it by that path -, named by the file's path, size and time, and read again from there; scene_pack copies it
beside a scene that should travel.
"""
import hashlib
import math
import os
import xml.etree.ElementTree as ET

UPS = {  # a file's up axis to z up (RViz, Gazebo): Y_UP turned about x, X_UP about y
    "Z_UP": lambda p: p,
    "Y_UP": lambda p: (p[0], -p[2], p[1]),
    "X_UP": lambda p: (-p[2], p[1], p[0]),
}


def _tag(e):
    return e.tag.rsplit("}", 1)[-1]


def _kids(e, name):
    return [k for k in e if _tag(k) == name]


def _kid(e, name):
    return next((k for k in e if _tag(k) == name), None)


def _floats(text):
    return [float(x) for x in (text or "").split()]


def _ints(text):
    return [int(x) for x in (text or "").split()]


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _apply(m, p):
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


def _local(node):
    """A node's own transform: its <matrix>, <translate>, <rotate>, <scale> in the order written."""
    m = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for t in node:
        name, v = _tag(t), _floats(t.text)
        if name == "matrix" and len(v) == 16:
            step = [v[0:4], v[4:8], v[8:12], v[12:16]]  # row-major, as Collada writes it
        elif name == "translate" and len(v) == 3:
            step = [[1, 0, 0, v[0]], [0, 1, 0, v[1]], [0, 0, 1, v[2]], [0, 0, 0, 1]]
        elif name == "scale" and len(v) == 3:
            step = [[v[0], 0, 0, 0], [0, v[1], 0, 0], [0, 0, v[2], 0], [0, 0, 0, 1]]
        elif name == "rotate" and len(v) == 4:
            x, y, z, a = v
            n = math.sqrt(x * x + y * y + z * z) or 1.0
            x, y, z = x / n, y / n, z / n
            c, s, k = math.cos(math.radians(a)), math.sin(math.radians(a)), 1 - math.cos(math.radians(a))
            step = [[c + x * x * k, x * y * k - z * s, x * z * k + y * s, 0], [y * x * k + z * s, c + y * y * k, y * z * k - x * s, 0],
                    [z * x * k - y * s, z * y * k + x * s, c + z * z * k, 0], [0, 0, 0, 1]]
        else:
            continue
        m = _mat_mul(m, step)
    return m


class _Document:
    def __init__(self, path):
        self.root = ET.parse(path).getroot()
        self.ids = {e.get("id"): e for e in self.root.iter() if e.get("id")}
        asset = _kid(self.root, "asset")
        unit = _kid(asset, "unit") if asset is not None else None
        up = _kid(asset, "up_axis") if asset is not None else None
        self.metre = float(unit.get("meter", "1")) if unit is not None else 1.0
        self.up = UPS.get((up.text or "").strip() if up is not None else "Y_UP", UPS["Y_UP"])

    def ref(self, url):
        return self.ids.get((url or "").lstrip("#"))

    def source(self, url):
        """A <source>'s values as tuples of its accessor's stride."""
        s = self.ref(url)
        if s is None:
            return []
        if _tag(s) == "vertices":  # VERTEX → its POSITION
            pos = next((i for i in _kids(s, "input") if i.get("semantic") == "POSITION"), None)
            return self.source(pos.get("source")) if pos is not None else []
        values = _floats(_kid(s, "float_array").text if _kid(s, "float_array") is not None else "")
        common = _kid(s, "technique_common")
        acc = _kid(common, "accessor") if common is not None else None
        stride = int(acc.get("stride", "3")) if acc is not None else 3
        return [tuple(values[i:i + stride]) for i in range(0, len(values) - stride + 1, stride)]

    def diffuse(self, material_id):
        """A material's diffuse colour (r, g, b); grey when it has a texture or none."""
        m = self.ids.get(material_id)
        effect = self.ref(_kid(m, "instance_effect").get("url")) if m is not None and _kid(m, "instance_effect") is not None else None
        if effect is not None:
            for e in effect.iter():
                if _tag(e) == "diffuse":
                    colour = _kid(e, "color")
                    if colour is not None:
                        v = _floats(colour.text)
                        return tuple(v[:3]) if len(v) >= 3 else (0.7, 0.7, 0.7)
        return (0.7, 0.7, 0.7)

    def triangles(self, geometry, bound):
        """(corner points, colour) of a <geometry>'s every triangle in its own frame; bound: material symbol → id."""
        mesh = _kid(geometry, "mesh")
        if mesh is None:
            return
        for prim in mesh:
            kind = _tag(prim)
            if kind not in ("triangles", "polylist", "polygons"):
                continue
            inputs = _kids(prim, "input")
            stride = max((int(i.get("offset", "0")) for i in inputs), default=0) + 1
            vertex = next((i for i in inputs if i.get("semantic") == "VERTEX"), None)
            if vertex is None:
                continue
            points, at = self.source(vertex.get("source")), int(vertex.get("offset", "0"))
            colour_in = next((i for i in inputs if i.get("semantic") == "COLOR"), None)
            colours = self.source(colour_in.get("source")) if colour_in is not None else None
            colour_at = int(colour_in.get("offset", "0")) if colour_in is not None else 0
            flat = self.diffuse(bound.get(prim.get("material"), prim.get("material")))
            if kind == "triangles":
                polygons = [(_ints(p.text), None) for p in _kids(prim, "p")]
            elif kind == "polylist":
                polygons = [(_ints(p.text), _ints(_kid(prim, "vcount").text)) for p in _kids(prim, "p")]
            else:
                polygons = [(_ints(p.text), [len(_ints(p.text)) // stride]) for p in _kids(prim, "p")]
            for indices, counts in polygons:
                corners = len(indices) // stride
                counts = counts or [3] * (corners // 3)
                start = 0
                for n in counts:
                    poly = [indices[(start + k) * stride:(start + k + 1) * stride] for k in range(n)]
                    start += n
                    for k in range(1, n - 1):  # a fan
                        tri = (poly[0], poly[k], poly[k + 1])
                        if any(c[at] >= len(points) for c in tri):
                            continue
                        colour = flat
                        if colours:
                            picked = [colours[c[colour_at]] for c in tri if c[colour_at] < len(colours)]
                            if picked:  # the corners' colour tints the material's, as Blender and assimp mix them
                                colour = tuple(flat[i] * sum(p[i] for p in picked) / len(picked) for i in range(3))
                        yield [points[c[at]][:3] for c in tri], colour

    def walk(self, node, parent, out):
        world = _mat_mul(parent, _local(node))
        for child in node:
            name = _tag(child)
            if name == "node":
                self.walk(child, world, out)
            elif name == "instance_node":
                target = self.ref(child.get("url"))
                if target is not None:
                    self.walk(target, world, out)
            elif name == "instance_geometry":
                geometry = self.ref(child.get("url"))
                bound = {i.get("symbol"): (i.get("target") or "").lstrip("#") for i in child.iter() if _tag(i) == "instance_material"}
                if geometry is not None:
                    for corners, colour in self.triangles(geometry, bound):
                        out.append(([_apply(world, p) for p in corners], colour))

    def all_triangles(self):
        out, eye = [], [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
        scene = _kid(self.root, "scene")
        visual = _kid(scene, "instance_visual_scene") if scene is not None else None
        roots = [self.ref(visual.get("url"))] if visual is not None else [e for e in self.root.iter() if _tag(e) == "visual_scene"][:1]
        for root in roots:
            if root is not None:
                for node in _kids(root, "node"):
                    self.walk(node, eye, out)
        if not out:  # no scene placing them: every geometry as it is
            for g in (e for e in self.root.iter() if _tag(e) == "geometry"):
                out += list(self.triangles(g, {}))
        return out


def _cache_dir():
    """Where the OBJs live: the program's own data (as the core's userDataFolder: %APPDATA%, ~/Library/Application Support,
    $XDG_DATA_HOME or ~/.local/share, then Kinetica/Kinetica), not a cache - a scene names its OBJ by this path, and a
    cache is there to be cleaned: a cleaned ~/.cache once took a robot's meshes and the scene drew nothing."""
    home = os.path.expanduser("~")
    if os.environ.get("APPDATA"):
        base = os.environ["APPDATA"]
    elif os.path.isdir(os.path.join(home, "Library", "Application Support")):
        base = os.path.join(home, "Library", "Application Support")
    else:
        base = os.environ.get("XDG_DATA_HOME") or os.path.join(home, ".local", "share")
    folder = os.path.join(base, "Kinetica", "Kinetica", "collada")
    os.makedirs(folder, exist_ok=True)
    return folder


def triangles(path, up="z"):
    """The file's triangles in metres, z up (up="y": the editor's y up), each (three points, (r, g, b))."""
    doc = _Document(path)
    turn = doc.up if up == "z" else (lambda p, z=doc.up: (lambda q: (q[0], q[2], -q[1]))(z(p)))  # z up → y up: about x
    return [([turn(tuple(c * doc.metre for c in p)) for p in corners], colour) for corners, colour in doc.all_triangles()]


def read(path, up="z"):
    """The OBJ of a .dae (written once into the cache): its path. Raises ValueError when the file has no triangles."""
    st = os.stat(path)
    key = hashlib.sha1(f"{os.path.abspath(path)}|{st.st_size}|{st.st_mtime_ns}|{up}".encode()).hexdigest()[:16]
    stem = os.path.join(_cache_dir(), f"{os.path.splitext(os.path.basename(path))[0]}-{key}")
    if os.path.isfile(stem + ".obj"):
        return stem + ".obj"
    tris = triangles(path, up)
    if not tris:
        raise ValueError(f"{os.path.basename(path)}: no triangles")
    names = {}  # a colour (to 1/64) → its material's name
    for _, colour in tris:
        names.setdefault(tuple(round(c * 64) / 64 for c in colour), f"c{len(names)}")
    lines = [f"# {os.path.basename(path)} (Collada) as the editor reads it: metres, {up} up", f"mtllib {os.path.basename(stem)}.mtl"]
    current = None
    for k, (corners, colour) in enumerate(tris):
        name = names[tuple(round(c * 64) / 64 for c in colour)]
        if name != current:
            lines.append(f"usemtl {name}")
            current = name
        lines += [f"v {p[0]:.6g} {p[1]:.6g} {p[2]:.6g}" for p in corners]
        lines.append(f"f {3 * k + 1} {3 * k + 2} {3 * k + 3}")
    with open(stem + ".mtl", "w", encoding="utf-8") as f:
        f.writelines(f"newmtl {n}\nKd {c[0]:.4f} {c[1]:.4f} {c[2]:.4f}\n" for c, n in names.items())
    with open(stem + ".obj.part", "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    os.replace(stem + ".obj.part", stem + ".obj")  # whole or not at all: another reader never sees half
    return stem + ".obj"


def load(scene, path):
    """A .dae as a new shape, standing y up (scene_import of its OBJ)."""
    return scene.ed.scene_import(file=read(path, up="y"), name=os.path.splitext(os.path.basename(path))[0])
