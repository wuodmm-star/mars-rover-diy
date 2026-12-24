"""Autorouter step 3 (KiCad python): put route/result.json into the board, fill the GND zones, save.
Clears all tracks of rover_drive.kicad_pcb, adds the routed ones, writes it back (or to argv[1])."""
import json, os, sys
import pcbnew

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R = json.load(open(os.environ.get("AR_RESULT", f"{HERE}/route/result.json")))
b = pcbnew.LoadBoard(f"{HERE}/rover_drive.kicad_pcb")      # loads the project (net classes, rules) with it
for t in list(b.GetTracks()):                              # start from the placed, unrouted board
    if not t.IsLocked(): b.Remove(t)
L = {"F": pcbnew.F_Cu, "In2": pcbnew.In2_Cu, "B": pcbnew.B_Cu}
nets = b.GetNetsByName()
MM = pcbnew.FromMM
pt = lambda x, y: pcbnew.VECTOR2I(MM(float(x)), MM(float(y)))

for lay, x1, y1, x2, y2, w, net in R["tracks"]:
    if abs(x1 - x2) < 1e-6 and abs(y1 - y2) < 1e-6:
        continue
    t = pcbnew.PCB_TRACK(b)
    t.SetStart(pt(x1, y1)); t.SetEnd(pt(x2, y2))
    t.SetWidth(MM(float(w))); t.SetLayer(L[lay]); t.SetNet(nets[net])
    b.Add(t)
for x, y, d, dr, net in R["vias"]:
    v = pcbnew.PCB_VIA(b)
    v.SetPosition(pt(x, y)); v.SetWidth(MM(float(d))); v.SetDrill(MM(float(dr)))
    v.SetViaType(pcbnew.VIATYPE_THROUGH); v.SetNet(nets[net])
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    b.Add(v)

pcbnew.ZONE_FILLER(b).Fill(b.Zones())
out = sys.argv[1] if len(sys.argv) > 1 else f"{HERE}/rover_drive.kicad_pcb"
pcbnew.SaveBoard(out, b, True)                             # skip settings: keep the .kicad_pro as it is
print(len(R["tracks"]), "tracks", len(R["vias"]), "vias ->", out)
