"""Tidy the silkscreen of finished boards: smaller reference text, mounting-hole labels hidden, values off the silk layer.
Run in KiCad's python:  tidy_silk.py control_unit pod   (edits <name>.kicad_pcb in place; copper is not touched)."""
import sys; sys.path.insert(0, ".")
from pcbtools import *
for s in sys.argv[1:]:
    b = pcbnew.LoadBoard(s + ".kicad_pcb")
    for fp in b.GetFootprints():
        r = fp.Reference(); r.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8))); r.SetTextThickness(mm(0.12))
        if fp.GetReference().startswith("H"): r.SetVisible(False)
        fp.Value().SetVisible(False)
    pcbnew.SaveBoard(s + ".kicad_pcb", b); print(s, "tidied", len(b.GetFootprints()))
