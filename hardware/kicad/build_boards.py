"""Build the two PCBs from the schematics' netlists with real KiCad footprints, place them, save.
Run inside KiCad's Python:  flatpak run --env=V2V_FPDIR=/app/extensions/Library/footprints --command=python3 org.kicad.KiCad build_boards.py
Placement: big parts at fixed poses from layout_spec.py, small parts auto-placed near the part they connect to most. Routing is a separate step (route.py).
"""
import os, sys, math
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))) if False else None
sys.path.insert(0, "."); sys.path.insert(0, "../cad")
from pcbtools import *
import layout_spec as L
V = pcbnew.VECTOR2I
def vec(x, y): return V(mm(x), mm(y))

class Builder:
    def __init__(self, name, xml, outline_pts, holes, allowed, reserves):
        self.name, self.board = name, pcbnew.CreateEmptyBoard()
        self.comps, self.nets = netlist(xml)
        self.outline, self.holes, self.allowed, self.reserves = outline_pts, holes, allowed, reserves   # allowed(x,y)->bool; reserves: list of (x0,y0,x1,y1)
        self.fps, self.placed = {}, []
        self.netitems = {}
        for n in self.nets:
            ni = pcbnew.NETINFO_ITEM(self.board, n); self.board.Add(ni); self.netitems[n] = ni
        for ref, c in sorted(self.comps.items()):
            if ref.startswith("#"): continue
            fp = load_fp(c["fp"]); fp.SetReference(ref); fp.SetValue(c["value"][:30]); self.board.Add(fp); self.fps[ref] = fp
        for n, nodes in self.nets.items():
            for ref, pin in nodes:
                if ref in self.fps:
                    for p in self.fps[ref].Pads():
                        if p.GetNumber() == pin: p.SetNet(self.netitems[n])
        for (a, b) in zip(outline_pts, outline_pts[1:] + outline_pts[:1]): self.seg(a, b)
        for i, (x, y, d) in enumerate(holes):
            h = load_fp("MountingHole:MountingHole_%.1fmm_M%s" % (d, "3" if d > 3 else "2.5") if False else "MountingHole:MountingHole_3.2mm_M3")
            h.SetReference("H%d" % (i + 1)); h.SetPosition(vec(x, y)); self.board.Add(h)
        self.score = self._scores()
    def seg(self, a, b):
        s = pcbnew.PCB_SHAPE(self.board); s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(vec(*a)); s.SetEnd(vec(*b))
        s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(mm(0.1)); self.board.Add(s)
    def box(self, fp):
        c = fp.GetCourtyard(pcbnew.F_CrtYd if not fp.IsFlipped() else pcbnew.B_CrtYd).BBox()
        if c.GetWidth() == 0:
            c = pcbnew.BOX2I()
            for p in fp.Pads(): c.Merge(p.GetBoundingBox())
        return (pcbnew.ToMM(c.GetX()), pcbnew.ToMM(c.GetY()), pcbnew.ToMM(c.GetX() + c.GetWidth()), pcbnew.ToMM(c.GetY() + c.GetHeight()))
    def put(self, ref, cx, cy, rot=0, back=False):
        fp = self.fps[ref]; fp.SetPosition(vec(0, 0)); fp.SetOrientationDegrees(rot)
        if back: fp.Flip(vec(0, 0), False)
        x0, y0, x1, y1 = self.box(fp)
        fp.SetPosition(vec(cx - (x0 + x1) / 2, cy - (y0 + y1) / 2))
        self.placed.append(ref)
    def put_origin(self, ref, ox, oy, rot=0):
        fp = self.fps[ref]; fp.SetOrientationDegrees(rot); fp.SetPosition(vec(ox, oy)); self.placed.append(ref)
    def ok(self, ref, margin=0.4):
        b = self.box(self.fps[ref]); x0, y0, x1, y1 = b
        for (cx, cy) in ((x0, y0), (x1, y0), (x0, y1), (x1, y1), ((x0 + x1) / 2, y0), ((x0 + x1) / 2, y1)):
            if not self.allowed(cx, cy): return False
        for (hx, hy, d) in self.holes:                 # keep clear of mounting holes and screw heads
            r = 3.6
            if x0 - r < hx < x1 + r and y0 - r < hy < y1 + r: return False
        for (a0, b0, a1, b1) in self.reserves:
            if x0 < a1 and x1 > a0 and y0 < b1 and y1 > b0: return False
        for o in self.placed:
            if o == ref: continue
            ob = self.box(self.fps[o]); same_side = self.fps[o].IsFlipped() == self.fps[ref].IsFlipped()
            if not same_side: continue
            if x0 - margin < ob[2] and x1 + margin > ob[0] and y0 - margin < ob[3] and y1 + margin > ob[1]: return False
        return True
    def _scores(self):
        sc = {}
        for n, nodes in self.nets.items():
            if n == "GND" or len(nodes) < 2: continue
            refs = [r for r, _ in nodes if r in self.fps]; w = 1.0 / (len(set(refs)) - 1) if len(set(refs)) > 1 else 0
            for a in set(refs):
                for b in set(refs):
                    if a != b: sc[(a, b)] = sc.get((a, b), 0) + w
        return sc
    def auto(self, rest):
        todo = [r for r in rest if r not in self.placed]
        while todo:
            best = None
            for r in todo:
                for o in self.placed:
                    s = self.score.get((r, o), 0)
                    if o.startswith("H"): continue
                    if best is None or s > best[0]: best = (s, r, o)
            s, r, anchor = best
            ab = self.box(self.fps[anchor]); ax, ay = (ab[0] + ab[2]) / 2, (ab[1] + ab[3]) / 2
            fp = self.fps[r]; done = False
            for rad in [i * 0.6 for i in range(0, 90)]:
                for k in range(0, 16 if rad else 1):
                    ang = 2 * math.pi * k / 16
                    for rot in (0, 90):
                        self.put(r, ax + rad * math.cos(ang), ay + rad * math.sin(ang), rot); self.placed.pop()
                        if self.ok(r): done = True; break
                    if done: break
                if done: break
            if not done: print("COULD NOT PLACE", r); fp.SetPosition(vec(5, 5))
            self.placed.append(r); todo.remove(r)
    def save(self, path):
        pcbnew.SaveBoard(path, self.board)

# ======================= control unit =======================
if os.environ.get('V2V_ONLY', '') != 'pod':
    Bd = L.CONTROL_BOARD; bw, bh, nx = Bd["w"], Bd["h"], Bd["notch"]; ox, oy = Bd["x"], Bd["y"]
    pts = [(nx, 0), (bw - nx, 0), (bw - nx, nx), (bw, nx), (bw, bh - nx), (bw - nx, bh - nx), (bw - nx, bh), (nx, bh), (nx, bh - nx), (0, bh - nx), (0, nx), (nx, nx)]
    def allowed_c(x, y):
        if x < 0.5 or x > bw - 0.5 or y < 0.5 or y > bh - 0.5: return False
        if (x < nx and y < nx) or (x > bw - nx and y < nx) or (x < nx and y > bh - nx) or (x > bw - nx and y > bh - nx): return False
        return True
    holes = [(x - ox, y - oy, 3.2) for x, y in Bd["holes"]]
    EX, EY = 49 + 9, 0   # ESP32 body: 18 x 25.5 mm, antenna end at the board edge (board x 49..67)
    C = Builder("control_unit", "control_unit.xml", pts, holes, allowed_c, [(EX - 10, 0, EX + 10, 27.5)])
    C.put_origin("U3", EX, EY + 20.0)                     # module origin is 20 mm below its antenna end (from the footprint)
    C.put("K1", 93, 61.5)                                  # relay (17.1 x 23.1 courtyard)
    C.put("J3", 29, 79, 0); C.put("J1", 49, 79, 0); C.put("J4", 69, 79, 0)
    C.put("J5", 10.5, 37, 90); C.put("J2", 22, 40, 0)
    C.put("SW1", 25, 12); C.put("SW2", 25, 22); C.put("D8", 59, 43)
    C.put("U1", 85, 27); C.put("U2", 95, 10); C.put("U4", 76, 33)
    C.auto(["Q1", "L1", "C1", "D1", "D2", "F1", "F2", "D5"] + [r for r in sorted(C.fps) if r not in C.placed])
    C.save("control_unit.kicad_pcb")
    print("control unit placed", len(C.placed))


if os.environ.get('V2V_ONLY', '') == 'control': sys.exit(0)
# ======================= pod =======================
pcb = L.POD_PARTS["Vertical PCB (carrier)"][0]; pw, ph = pcb[3], pcb[5]
pp = [(0, 0), (pw, 0), (pw, ph), (0, ph)]
pholes = [(x - pcb[0], ph - (z - pcb[2]), 2.7) for x, z in L.POD_BOARD_HOLES]
def allowed_p(x, y): return 0.5 <= x <= pw - 0.5 and 0.5 <= y <= ph - 0.5
# keep-out for auto-placed parts: through-hole pins must not sit under the AG15 (back face) or in the patch keep-out
AGX, AGY = 20.0, 24.0
reserves = [(AGX - 14.5, AGY - 16.5, AGX + 14.5, AGY + 16.5)] + [(px - 7.0, py - 7.5, px + 8.0, py + 6.0) for (px, py) in L.DCP_PIN_BOARD]
P = Builder("pod", "pod.xml", pp, pholes, allowed_p, reserves)
# Front face (F.Cu) carries the two 5.9 GHz patches, the GNSS U.FL socket and small parts; the AG15, the barometer and the
# feed lines are on the back (B.Cu), as in the Taoglas footprint (patch on the ground-plane side, transmission line on the other).
for ref, (px, py) in zip(("AE1", "AE2"), L.DCP_PIN_BOARD):      # AE1 = RF_LOW (lower), AE2 = RF_HIGH (upper); pin = footprint origin
    P.put_origin(ref, px, py, 0)
P.put("U2", AGX, AGY, 0, back=True)                     # AG15 placeholder, back face
P.put("AE3", 30, 6, 0)                                  # GNSS cable socket, front face above the AG15, near the roof
P.put("U3", 60, 24, 0, back=True)                       # barometer on the back face
P.put("J1", 72, 26, 0)                                  # pod cable header; at rot 0 the mating pins point +X toward the rear cable exit
fixed_pod = list(P.placed)
P.auto([r for r in sorted(P.fps) if r not in P.placed])
# keep-out rings around the feed pins (copper pour only; tracks and vias stay allowed): 3.0 mm on the patch side, 3.5 mm on the line side
import math as _m
for ref in ("AE1", "AE2"):
    c = P.fps[ref].GetPosition()
    for layer, d in ((pcbnew.F_Cu, 3.0), (pcbnew.B_Cu, 3.5)):
        z = pcbnew.ZONE(P.board); z.SetIsRuleArea(True); z.SetLayer(layer)
        z.SetDoNotAllowZoneFills(True); z.SetDoNotAllowTracks(False); z.SetDoNotAllowVias(False); z.SetDoNotAllowPads(False); z.SetDoNotAllowFootprints(False)
        ch = z.Outline(); ch.NewOutline()
        for k in range(24):
            a_ = 2 * _m.pi * k / 24; ch.Append(pcbnew.VECTOR2I(c.x + int(mm(d / 2) * _m.cos(a_)), c.y + int(mm(d / 2) * _m.sin(a_))))
        P.board.Add(z)
for r in sorted(P.placed):
    if not r.startswith("H") and r not in fixed_pod and not P.ok(r, 0.2): print("PLACEMENT CHECK FAILS for", r)
P.save("pod.kicad_pcb")
print("pod placed", len(P.placed))
