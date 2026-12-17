"""Enclosure solids for the two-part product (D9, D13, D14). Run inside FreeCAD:
   freecad.cmd -c "exec(open('/home/deb/V2V Headlight Module/hardware/cad/build_enclosures_fc.py').read())"
All dimensions in mm. Wall thicknesses, hole sizes, magnet size and screw sizes are ASSUMED placeholders. [VERIFY]
"""
import sys, json, FreeCAD, Part, Mesh, MeshPart
HERE = "/home/deb/V2V Headlight Module/hardware/cad"
sys.path.insert(0, HERE)
import layout_spec as L
V = FreeCAD.Vector
def box(x, y, z, dx, dy, dz): return Part.makeBox(dx, dy, dz, V(x, y, z))
def cyl(cx, cy, z, d, h, axis=(0, 0, 1)): return Part.makeCylinder(d / 2.0, h, V(cx, cy, z), V(*axis))

W = 3.0   # control unit wall, floor and lid
IX, IY, IZ = L.CONTROL_INTERIOR[3:6]
# ---- control unit tray: outer (IX+2W) x (IY+2W) x (IZ+W); interior origin at (W, W, W) ----
tray = box(0, 0, 0, IX + 2*W, IY + 2*W, IZ + W).cut(box(W, W, W, IX, IY, IZ))
for n, (bx, _) in L.CONTROL_PARTS.items():
    if n.startswith("Corner post"):
        x, y, z, dx, dy, dz = bx
        tray = tray.fuse(box(W + x, W + y, W, dx, dy, IZ))
        tray = tray.cut(cyl(W + x + dx/2, W + y + dy/2, W + IZ - 12, 2.5, 12))   # M3 self-tap pilot [ASSUMED]
# board standoffs: hole positions from hardware/kicad/outlines.py (hole positions are in layout_spec.CONTROL_BOARD)
BOSS_H, BOSS_D = L.CONTROL_BOARD['standoff_h'], L.CONTROL_BOARD['standoff_d']      # ASSUMED; M3 self-tap pilot 2.5 mm, 5 mm deep [ASSUMED]
BOARD_HOLES = L.CONTROL_BOARD['holes']
for hx, hy in BOARD_HOLES:
    tray = tray.fuse(cyl(W + hx, W + hy, W - 0.5, BOSS_D, BOSS_H + 0.5))
    tray = tray.cut(cyl(W + hx, W + hy, W + BOSS_H - 5, 2.5, 5.5))
# cable holes
for name, wall, u, h, d in L.CONTROL_PORTS:
    z = W + h
    if wall == "+Y": tray = tray.cut(cyl(W + u, IY + W - 1, z, d, W + 2, (0, 1, 0)))
    if wall == "-X": tray = tray.cut(cyl(-1, W + u, z, d, W + 2, (1, 0, 0)))
    if wall == "-Y": tray = tray.cut(cyl(W + u, -1, z, d, W + 2, (0, 1, 0)))
# two mounting tabs on the long sides (cable-tie / screw slots) [ASSUMED]
for tx in (-12, IX + 2*W):
    tab = box(tx, (IY + 2*W)/2 - 8, 0, 12, 16, 3)
    tab = tab.cut(cyl(tx + 6, (IY + 2*W)/2, -1, 5, 5))
    tray = tray.fuse(tab)
tray = tray.removeSplitter()
# ---- lid: flat plate, 4 screw holes at the post centres, LED hole ----
lid = box(0, 0, 0, IX + 2*W, IY + 2*W, W)
for n, (bx, _) in L.CONTROL_PARTS.items():
    if n.startswith("Corner post"):
        x, y, z, dx, dy, dz = bx
        lid = lid.cut(cyl(W + x + dx/2, W + y + dy/2, -1, 3.4, W + 2))
lx, ly, ld = L.CONTROL_LED
lid = lid.cut(cyl(W + lx, W + ly, -1, ld, W + 2))
lid.translate(V(0, 0, 0))

# ---- roof pod. Interior origin (0,0,0); shell wall 2 mm; base plate below z=0 ----
PX, PY, PZ = L.POD_INTERIOR[3:6]
SW = 2.0
shell = box(-SW, -SW, 0, PX + 2*SW, PY + 2*SW, PZ + SW).cut(box(0, 0, -1, PX, PY, PZ + 1))
shell = shell.cut(cyl(76, 15, PZ - 1, 8, SW + 2))                          # light-sensor window
shell = shell.cut(cyl(PX - 1, 15, 12, 9, SW + 2, (1, 0, 0)))                # cable exit (rear, +X)
shell = shell.cut(cyl(46, -SW - 1, 30, 3, SW + 2, (0, 1, 0)))               # barometer vent (-Y side)
# pod PCB posts: board plane is y = 12 .. 13.6; four 6 mm posts reach from the -Y wall to the board back face. PCB holes at board (4,4),(60,4),(4,44),(60,44), board origin x=2, z=4
POD_POSTS = L.POD_BOARD_HOLES
for px, pz in POD_POSTS:
    shell = shell.fuse(cyl(px, -0.5, pz, 6.0, 12.5, (0, 1, 0)))                # 12 mm long (y 0..12), 6 mm dia [ASSUMED]
    shell = shell.cut(cyl(px, 3.0, pz, 2.1, 9.5, (0, 1, 0)))                   # M2.5 pilot hole 2.1 mm, 9 mm deep [ASSUMED]; screw enters from the front face
shell = shell.removeSplitter()
# base plate 5 mm thick, 4 mm wider all round than the shell; lip 2 mm fits the shell interior
base = box(-SW - 2, -SW - 2, -5, PX + 2*SW + 4, PY + 2*SW + 4, 5)
for cx, cy in ((10, 2), (PX - 10, 2), (10, PY - 2), (PX - 10, PY - 2)):
    base = base.cut(cyl(cx, cy, -5 - 1, 10, 3 + 1))                         # 10 x 3 mm magnet pockets [ASSUMED]
base = base.fuse(box(0.3, 0.3, 0, PX - 0.6, PY - 0.6, 2)).removeSplitter()

solids = {"control_unit_tray": tray, "control_unit_lid": lid, "pod_shell": shell, "pod_base": base}
doc = FreeCAD.newDocument("V2V_enclosures")
meshes = {}
report = {}
for i, (n, s) in enumerate(solids.items()):
    o = doc.addObject("Part::Feature", n); o.Shape = s
    b = s.BoundBox
    report[n] = dict(valid=s.isValid(), solids=len(s.Solids), volume=round(s.Volume), bbox=[round(b.XLength, 1), round(b.YLength, 1), round(b.ZLength, 1)])
    m = MeshPart.meshFromShape(s, LinearDeflection=0.1, AngularDeflection=0.3)
    m.write(HERE + "/%s.stl" % n)
    meshes[n] = {"v": [[p.x, p.y, p.z] for p in m.Points], "f": [list(f.PointIndices) for f in m.Facets]}
doc.recompute()
doc.saveAs(HERE + "/V2V_enclosures.FCStd")
Part.export(list(doc.Objects), HERE + "/V2V_enclosures.step")
json.dump({"report": report, "meshes": meshes}, open(HERE + "/_enclosure_mesh.json", "w"))
for n, r in report.items(): print("RESULT", n, r)
