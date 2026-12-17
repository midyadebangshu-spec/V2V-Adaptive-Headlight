"""Import a Freerouting session, drop the RF nets (not routed on purpose), add GND pours, save."""
import sys; sys.path.insert(0, ".")
from pcbtools import *
RF = {"/RF_LOW", "/RF_HIGH", "/RF_GNSS", "/ANT_GNSS"}
for s in sys.argv[1:]:
    b = pcbnew.LoadBoard(s + ".kicad_pcb")
    ok = pcbnew.ImportSpecctraSES(b, s + ".ses"); print(s, "ses import", flush=True) if False else print(s, "ses import", ok, "tracks", len(b.GetTracks()))
    print('removing RF', flush=True)
    for t in list(b.GetTracks()):
        if t.GetNetname() in RF: b.RemoveNative(t)
    outline = [i for i in b.GetDrawings() if i.GetLayer() == pcbnew.Edge_Cuts and i.GetShape() == pcbnew.SHAPE_T_SEGMENT]
    print('zones', flush=True)
    gnd = b.FindNet("GND")
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(b); z.SetLayer(layer); z.SetNet(gnd); z.SetLocalClearance(mm(0.25)); z.SetMinThickness(mm(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        ch = z.Outline(); ch.NewOutline()
        bb = b.GetBoardEdgesBoundingBox()
        pts = [(bb.GetX(), bb.GetY()), (bb.GetRight(), bb.GetY()), (bb.GetRight(), bb.GetBottom()), (bb.GetX(), bb.GetBottom())]
        for (x, y) in pts: ch.Append(pcbnew.VECTOR2I(x, y))
        b.Add(z)
    print('filling', flush=True)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(s + "_routed.kicad_pcb", b); print("saved", s + "_routed.kicad_pcb")
