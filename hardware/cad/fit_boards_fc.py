"""Fit the real routed boards (3D STEP exported by kicad-cli, real component models) into the case solids and test interference.
Run: freecad.cmd -c "exec(open('.../fit_boards_fc.py').read())"   (needs V2V_enclosures.FCStd from build_enclosures_fc.py and the *_board.step files in ../kicad)
No rotation of the board that would mirror it: control board is placed as exported (KiCad y-down becomes CAD y-up, so the board's front edge is at the +Y side),
pod board is rotated -90 deg about X so its front face points to +Y.
"""
import sys, json, FreeCAD, Part
HERE = "/home/deb/V2V Headlight Module/hardware/cad"; K = "/home/deb/V2V Headlight Module/hardware/kicad"
sys.path.insert(0, HERE)
import layout_spec as L
V = FreeCAD.Vector
W = 3.0
enc = FreeCAD.openDocument(HERE + "/V2V_enclosures.FCStd")
S = {o.Name: o.Shape.copy() for o in enc.Objects}; FreeCAD.closeDocument(enc.Name)
def tr(s, x, y, z): s = s.copy(); s.translate(V(x, y, z)); return s
def report(name, board, cases, extra):
    out = {"name": name, "interference": []}
    bb = board.BoundBox
    out["bbox"] = [round(v, 2) for v in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)]
    solids = board.Solids
    for cn, cs in cases.items():
        cb = cs.BoundBox
        for i, so in enumerate(solids):
            sb = so.BoundBox
            if not cb.intersect(sb): continue
            v = so.common(cs).Volume
            if v > 0.5:
                c = sb.Center; out["interference"].append([cn, "board solid %d at (%.1f, %.1f, %.1f) size %.1f x %.1f x %.1f" % (i, c.x, c.y, c.z, sb.XLength, sb.YLength, sb.ZLength), round(v, 1)])
    for en, es in extra.items():
        esb = es.BoundBox
        for i, so in enumerate(solids):
            if not esb.intersect(so.BoundBox): continue
            v = so.common(es).Volume
            if v > 0.5: out["interference"].append([en, "board solid %d" % i, round(v, 1)])
    return out
# ---------------- control unit ----------------
b = Part.read(K + "/control_unit_board.step")
bb = b.BoundBox; print("RESULT control STEP bbox", [round(v, 2) for v in (bb.XMin, bb.YMin, bb.ZMin, bb.XMax, bb.YMax, bb.ZMax)])
B = L.CONTROL_BOARD
# board bottom face z = bb.ZMin -> W + 6 ; board x 0..116 -> W + 1 ; board y (up) -> W + 1 + 86 at y=0 edge (STEP y max)
cb = tr(b, W + B["x"] - bb.XMin, W + B["y"] + B["h"] - bb.YMax, W + B["z"] - 0.0)    # board bottom face is z = 0 in the STEP; through-hole pins stick out below it
cases = {"tray": S["control_unit_tray"], "lid": tr(S["control_unit_lid"], 0, 0, W + L.CONTROL_INTERIOR[5])}
extra_c = {}
for n, (bx, _) in L.CONTROL_PARTS.items():
    if n.startswith(("M3 screw", "Status LED")):
        x, y, z, dx, dy, dz = bx; extra_c[n] = Part.makeBox(dx, dy, dz, V(x + W, y + W, z + W))
r = report("control unit", cb, cases, extra_c)
r["lid_underside_z"] = W + L.CONTROL_INTERIOR[5]; r["tallest_part_z"] = round(cb.BoundBox.ZMax, 2); r["lid_gap_mm"] = round(r["lid_underside_z"] - cb.BoundBox.ZMax, 2)
print("RESULT", json.dumps(r))
# ---------------- pod ----------------
p = Part.read(K + "/pod_board.step"); pbb = p.BoundBox
print("RESULT pod STEP bbox", [round(v, 2) for v in (pbb.XMin, pbb.YMin, pbb.ZMin, pbb.XMax, pbb.YMax, pbb.ZMax)])
p = p.copy(); p.rotate(V(0, 0, 0), V(1, 0, 0), -90)
q = p.BoundBox
pcb = L.POD_PARTS["Vertical PCB (carrier)"][0]
# after rotation: x unchanged, y' = z (thickness axis, board bottom at q.YMin?), z' = -y. Place board face at y = 12 (the face that is z=0 in the STEP), x at 2, board top row (STEP y max -> z' min) at pod z = 4
pp = tr(p, pcb[0] - pbb.XMin, pcb[1] - 0.0, pcb[2] - q.ZMin)
pod_cases = {"shell": S["pod_shell"], "base": S["pod_base"]}
extra = {}
for n in [k for k in L.POD_PARTS if k.startswith(("5.9", "GNSS", "Light", "M2.5"))]:
    x, y, z, dx, dy, dz = L.POD_PARTS[n][0]; extra[n] = Part.makeBox(dx, dy, dz, V(x, y, z))
r2 = report("roof pod", pp, pod_cases, extra)
print("RESULT", json.dumps(r2))
doc = FreeCAD.newDocument("V2V_assembly"); objs = []
def add(n, s): o = doc.addObject("Part::Feature", n); o.Shape = s; objs.append(o)
add("control_tray", cases["tray"]); add("control_lid", cases["lid"]); add("control_board", cb)
POD_X = 170.0
add("pod_shell", tr(S["pod_shell"], POD_X, 0, 0)); add("pod_base", tr(S["pod_base"], POD_X, 0, 0)); add("pod_board", tr(pp, POD_X, 0, 0))
for n, s in extra.items(): add(n.replace(" ", "_").replace("(", "").replace(")", "").replace(".", "_"), tr(s, POD_X, 0, 0))
doc.recompute(); doc.saveAs(HERE + "/V2V_assembly.FCStd"); Part.export(objs, HERE + "/V2V_assembly.step"); print("RESULT assembly saved")
