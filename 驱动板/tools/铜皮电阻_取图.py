import pcbnew,sys,json
b=pcbnew.LoadBoard(sys.argv[1]);LAY=[pcbnew.F_Cu,pcbnew.In1_Cu,pcbnew.In2_Cu,pcbnew.B_Cu]
out={}
for net in ['/VM','/GND','/M1A','/M1B','/M2A','/M2B','/SP1','/SP2']:
    P={l:pcbnew.SHAPE_POLY_SET() for l in LAY};pads=[];vias=[]
    for z in b.Zones():
        if z.GetNetname()==net:
            for l in LAY:
                if z.IsOnLayer(l): P[l].Append(z.GetFilledPolysList(l))
    for f in b.GetFootprints():
        for p in f.Pads():
            if p.GetNetname()==net:
                q=p.GetPosition();bb=p.GetBoundingBox();th=p.GetDrillSize().x>0
                pads.append([f.GetReference(),p.GetNumber(),q.x/1e6,q.y/1e6,bb.GetWidth()/1e6,bb.GetHeight()/1e6,'T' if th else ('F' if p.IsOnLayer(pcbnew.F_Cu) else 'B')])
                for l in LAY:
                    if p.IsOnLayer(l): p.TransformShapeToPolygon(P[l],l,0,5000,pcbnew.ERROR_INSIDE)
    for t in b.GetTracks():
        if t.GetNetname()==net:
            if t.Type()==pcbnew.PCB_VIA_T: vias.append([t.GetPosition().x/1e6,t.GetPosition().y/1e6,t.GetDrillValue()/1e6])
            for l in LAY:
                if t.IsOnLayer(l): t.TransformShapeToPolygon(P[l],l,0,5000,pcbnew.ERROR_INSIDE)
    poly={}
    for i,l in enumerate(LAY):
        P[l].Simplify();r=[]
        for k in range(P[l].OutlineCount()):
            o=P[l].Outline(k);r.append([[[o.CPoint(j).x/1e6,o.CPoint(j).y/1e6] for j in range(o.PointCount())]]+[[[h.CPoint(j).x/1e6,h.CPoint(j).y/1e6] for j in range(h.PointCount())] for h in [P[l].Hole(k,m) for m in range(P[l].HoleCount(k))]])
        poly['FIJB'[i]]=r
    out[net]={'poly':poly,'pads':pads,'vias':vias}
json.dump(out,open(sys.argv[2],'w'))
for n,d in out.items(): print(n,[(p[0]+'-'+p[1],p[6]) for p in d['pads'] if p[0][0] in 'QRWJD' or p[6]=='T'][:16],len(d['vias']))
