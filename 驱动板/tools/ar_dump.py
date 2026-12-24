"""Autorouter step 1 (KiCad python): dump board geometry to route/geom.json.
Pads as polygons per copper layer, holes, outline, keep-out areas, net classes."""
import json, os, sys
import pcbnew

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
b = pcbnew.LoadBoard(f"{HERE}/rover_drive.kicad_pcb")
NM = 1e6
LAYERS = {pcbnew.F_Cu: "F", pcbnew.In1_Cu: "In1", pcbnew.In2_Cu: "In2", pcbnew.B_Cu: "B"}


def polys(ps):
    out = []
    for i in range(ps.OutlineCount()):
        o = ps.Outline(i)
        out.append([(o.CPoint(j).x / NM, o.CPoint(j).y / NM) for j in range(o.PointCount())])
    return out


pads = []
for fp in b.GetFootprints():
    for p in fp.Pads():
        ent = {"ref": fp.GetReference(), "num": p.GetNumber(), "net": p.GetNetname(),
               "x": p.GetPosition().x / NM, "y": p.GetPosition().y / NM, "layers": {}, "hole": None,
               "attr": int(p.GetAttribute())}
        for L, nm in LAYERS.items():
            if p.IsOnLayer(L) and p.FlashLayer(L):
                ps = pcbnew.SHAPE_POLY_SET()
                p.TransformShapeToPolygon(ps, L, 0, int(0.005 * NM), pcbnew.ERROR_OUTSIDE)
                ent["layers"][nm] = polys(ps)
        if p.GetDrillSizeX() > 0:
            ent["hole"] = [p.GetPosition().x / NM, p.GetPosition().y / NM,
                           p.GetDrillSizeX() / NM, p.GetDrillSizeY() / NM]
        pads.append(ent)

# 预先铺好的大电流铜皮和过孔，当作焊盘交给布线程序
for z in b.Zones():
    if z.GetZoneName().startswith("PWR"):
        for L,nm in LAYERS.items():
            if z.IsOnLayer(L):
                ps=pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(L));ps.Fracture() if hasattr(ps,'Fracture') else None
                for poly in polys(ps):
                    pads.append({"ref":z.GetZoneName(),"num":nm,"net":z.GetNetname(),"x":sum(q[0] for q in poly)/len(poly),"y":sum(q[1] for q in poly)/len(poly),"layers":{nm:[poly]},"hole":None,"attr":1})
import math
for t in b.GetTracks():
    if t.Type()==pcbnew.PCB_VIA_T:
        x,y=t.GetPosition().x/NM,t.GetPosition().y/NM;c=[(x+.26*math.cos(a*math.pi/8),y+.26*math.sin(a*math.pi/8)) for a in range(16)]
        pads.append({"ref":"VIA","num":str(len(pads)),"net":t.GetNetname(),"x":x,"y":y,"layers":{n:[c] for n in("F","In2","B")},"hole":[x,y,.3,.3],"attr":0})

outline = pcbnew.SHAPE_POLY_SET()
b.GetBoardPolygonOutlines(outline, True)
keep = []
for z in b.Zones():
    if z.GetIsRuleArea():
        keep.append({"name": z.GetZoneName(), "poly": polys(z.Outline()),
                     "layers": [LAYERS[L] for L in LAYERS if z.IsOnLayer(L)]})

ds = b.GetDesignSettings()
ns = json.load(open(f"{HERE}/rover_drive.kicad_pro", encoding="utf-8"))["net_settings"]   # SWIG netclass is opaque here
classes = {c["name"]: c for c in ns["classes"]}
pat = {p["pattern"]: p["netclass"] for p in ns["netclass_patterns"]}
nets = {}
for name in b.GetNetsByName().keys():
    name = str(name)
    if not name:
        continue
    c = classes[pat.get(name, "Default")]
    nets[name] = {"cls": c["name"], "w": c["track_width"], "clr": c["clearance"],
                  "via": c["via_diameter"], "drill": c["via_drill"]}

json.dump({"pads": pads, "outline": polys(outline), "keepout": keep, "nets": nets,
           "edge_clr": ds.m_CopperEdgeClearance / NM}, open(f"{HERE}/route/geom.json", "w"), indent=0)
print(len(pads), "pads", len(nets), "nets", len(keep), "keepouts")
print({k: v for k, v in list(nets.items())[:3]})
