"""Write the tessellated assembly to asm.json for render_modules.py.
Run with FreeCAD:  freecad.cmd -c "exec(open('hardware/cad/dump_assembly_mesh.py').read())"  (from the repo root)."""
import FreeCAD, json
d = FreeCAD.openDocument("hardware/cad/V2V_assembly.FCStd")
out = {}
for o in d.Objects:
    s = getattr(o, "Shape", None)
    if s is None or s.isNull() or not s.Solids: continue
    sols = []
    for so in s.Solids:
        v, f = so.tessellate(0.08); bb = so.BoundBox
        sols.append({"v": [[p.x, p.y, p.z] for p in v], "f": [list(t) for t in f],
                     "bb": [bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax], "vol": so.Volume})
    out[o.Name] = sols
json.dump(out, open("asm.json", "w"))
