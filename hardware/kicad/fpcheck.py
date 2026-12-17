import sys; sys.path.insert(0, ".")
from pcbtools import *
for s in ("control_unit", "pod"):
    comps, nets = netlist(s + ".xml")
    pins = {}
    for n, nodes in nets.items():
        for ref, pin in nodes: pins.setdefault(ref, {})[pin] = n
    bad = 0
    for ref, c in sorted(comps.items()):
        if ref.startswith("#"): continue
        if not c["fp"]: print(s, ref, "NO FOOTPRINT", c["value"]); bad += 1; continue
        fp = load_fp(c["fp"]); padn = {p.GetNumber() for p in fp.Pads()}
        miss = set(pins.get(ref, {})) - padn
        if miss: print(s, ref, c["fp"], "nets on pins with no pad:", sorted(miss)); bad += 1
        bb = fp.GetBoundingBox(False, False)
        print(f"  {s} {ref:5s} {c['fp'].split(':')[1][:46]:46s} {pcbnew.ToMM(bb.GetWidth()):5.1f} x {pcbnew.ToMM(bb.GetHeight()):5.1f}  pads {len(padn)}")
    print(s, "problems:", bad)
