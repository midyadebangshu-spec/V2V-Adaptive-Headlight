import sys, os; sys.path.insert(0, ".")
from pcbtools import *
for s in sys.argv[1:]:
    b = pcbnew.LoadBoard(s + ".kicad_pcb"); print(s, "tracks", len(b.GetTracks()), "netclass of 12V_P:", b.FindNet("/12V_P").GetNetClassName() if b.FindNet("/12V_P") else "-")
    pcbnew.ExportSpecctraDSN(b, s + ".dsn")
