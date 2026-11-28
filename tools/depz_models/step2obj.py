"""STEP -> OBJ for the DEPZ device models (run with ~/Kinetica/tools/stepenv/bin/python):
   python step2obj.py in.stp out.obj [deflection_mm]
One OBJ object per solid, one material per XDE colour (Kd from the file), millimetres -> metres.
Prints what it found (solids, their boxes, colours) so the model can be understood before it is used."""
import sys, os, collections
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE, TopAbs_REVERSED
from OCP.TopoDS import TopoDS
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.Quantity import Quantity_Color
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TDF import TDF_LabelSequence
from OCP.XCAFDoc import XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv

src, dst = sys.argv[1], sys.argv[2]
defl = float(sys.argv[3]) if len(sys.argv) > 3 else 0.05
app = XCAFApp_Application.GetApplication_s()
doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF")); app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
rd = STEPCAFControl_Reader(); rd.SetColorMode(True); rd.SetNameMode(True)
assert rd.ReadFile(src) == 1, "read failed"; rd.Transfer(doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()); ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
free = TDF_LabelSequence(); st.GetFreeShapes(free)
print("free shapes:", free.Length())

def colour_of(shape):
    c = Quantity_Color()
    for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv):
        if ct.GetColor(shape, kind, c): return (round(c.Red(), 3), round(c.Green(), 3), round(c.Blue(), 3))
    return None

mats = collections.OrderedDict(); out = ["mtllib %s" % (os.path.splitext(os.path.basename(dst))[0] + ".mtl")]
nv = 0; summary = []
for k in range(1, free.Length() + 1):
    top = st.GetShape_s(free.Value(k))
    BRepMesh_IncrementalMesh(top, defl, False, 0.3, True)
    ex = TopExp_Explorer(top, TopAbs_SOLID); si = 0
    while ex.More():
        sol = ex.Current(); si += 1
        bb = Bnd_Box(); BRepBndLib.Add_s(sol, bb); x0, y0, z0, x1, y1, z1 = bb.Get()
        verts, faces = [], []
        fex = TopExp_Explorer(sol, TopAbs_FACE)
        solid_col = colour_of(sol); cols = collections.Counter()
        face_groups = collections.defaultdict(list)
        while fex.More():
            f = TopoDS.Face_s(fex.Current()); loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(f, loc)
            if tri is not None:
                col = colour_of(f) or solid_col or (0.5, 0.5, 0.5); cols[col] += 1
                tr = loc.Transformation(); base = len(verts)
                for i in range(1, tri.NbNodes() + 1):
                    p = tri.Node(i).Transformed(tr); verts.append((p.X() * 0.001, p.Y() * 0.001, p.Z() * 0.001))
                rev = f.Orientation() == TopAbs_REVERSED
                for i in range(1, tri.NbTriangles() + 1):
                    a, b, c = tri.Triangle(i).Get();
                    if rev: b, c = c, b
                    face_groups[col].append((base + a - 1, base + b - 1, base + c - 1))
            fex.Next()
        name = "solid%d_%d" % (k, si)
        out.append("o " + name)
        for v in verts: out.append("v %.6f %.6f %.6f" % v)
        for col, tris in face_groups.items():
            mn = "c%02x%02x%02x" % tuple(int(x * 255) for x in col); mats.setdefault(mn, col)
            out.append("usemtl " + mn)
            for a, b, c in tris: out.append("f %d %d %d" % (nv + a + 1, nv + b + 1, nv + c + 1))
        nv += len(verts)
        summary.append((name, [round(v, 1) for v in (x0, y0, z0, x1, y1, z1)], sum(len(t) for t in face_groups.values()), dict(cols)))
        ex.Next()
open(dst, "w").write("\n".join(out) + "\n")
open(os.path.splitext(dst)[0] + ".mtl", "w").write("\n".join("newmtl %s\nKd %.3f %.3f %.3f\nKs 0.3 0.3 0.3\nNs 80\n" % ((n,) + c) for n, c in mats.items()))
for s in summary: print(s[0], "box mm", s[1], "tris", s[2], "colours", list(s[3].items())[:4])
print("wrote", dst, "vertices", nv, "materials", len(mats))
