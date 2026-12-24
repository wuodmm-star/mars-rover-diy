"""给没接到地的背面/正面铜皮孤岛补接地过孔（在 ar_write.py 之后运行）。"""
import pcbnew,os,sys,math
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));MM=pcbnew.FromMM;fn=f"{H}/rover_drive.kicad_pcb"
LAY=[pcbnew.F_Cu,pcbnew.In1_Cu,pcbnew.In2_Cu,pcbnew.B_Cu]
def run():
    b=pcbnew.LoadBoard(fn);g=b.FindNet("/GND").GetNetCode();seen=[]
    for t in list(b.GetTracks()):      # 靠太近的重复接地孔去掉
        if t.Type()==pcbnew.PCB_VIA_T and t.GetNetCode()==g:
            p=t.GetPosition()
            if any(math.hypot(p.x-q.x,p.y-q.y)<MM(.3+.25) for q in seen): b.Remove(t);print("去掉重复孔",p.x/1e6-100,p.y/1e6-150)
            else: seen.append(p)
    pads=[p for f in b.GetFootprints() for p in f.Pads()];tr=list(b.GetTracks())
    holes=[(t.GetPosition(),t.GetDrillValue()/2) for t in tr if t.Type()==pcbnew.PCB_VIA_T]+[(p.GetPosition(),max(p.GetDrillSize().x,p.GetDrillSize().y)/2) for p in pads if p.GetDrillSize().x]
    gv=[q for q,_ in holes if any(q==t.GetPosition() and t.GetNetCode()==g for t in tr if t.Type()==pcbnew.PCB_VIA_T)]+[p.GetPosition() for p in pads if p.GetNetCode()==g and p.GetDrillSize().x]
    edge=pcbnew.SHAPE_POLY_SET();b.GetBoardPolygonOutlines(edge,False)
    keep=[z for z in b.Zones() if z.GetIsRuleArea()]+[z for f in b.GetFootprints() for z in f.Zones() if z.GetIsRuleArea()]
    other=[z for z in b.Zones() if not z.GetIsRuleArea() and z.GetNetCode()!=g]
    def bad(pt,r,clr):
        c=lambda s,x: s.Collide(pt,int(r+MM(x)))
        for q,hr in holes:
            if math.hypot(pt.x-q.x,pt.y-q.y)<hr+MM(.1+.26): return True
        for l in LAY:
            for it in pads+tr:
                if it.IsOnLayer(l) and it.GetNetCode()!=g and c(it.GetEffectiveShape(l),clr): return True
        for p in pads:                       # 不打在贴片焊盘上
            if not p.GetDrillSize().x and p.GetEffectiveShape(p.GetPrincipalLayer() if hasattr(p,'GetPrincipalLayer') else (pcbnew.B_Cu if p.IsOnLayer(pcbnew.B_Cu) else pcbnew.F_Cu)).Collide(pt,int(r)): return True
        for z in keep:
            if z.Outline().Collide(pt,int(r)): return True
        return edge.Outline(0).Distance(pt,True)<r+MM(.3)
    def pour(pt):                            # 会不会在大电流铜皮上挖洞
        return [z.GetZoneName() for z in other for l in LAY if z.IsOnLayer(l) and z.GetFilledPolysList(l).Collide(pt,int(MM(.43)))]
    add=0;fail=[]
    for z in b.Zones():
        if z.GetIsRuleArea() or z.GetNetCode()!=g: continue
        for l in LAY:
            if not z.IsOnLayer(l): continue
            fp=z.GetFilledPolysList(l)
            for i in range(fp.OutlineCount()):
                o=fp.Outline(i)
                if any(o.PointInside(q) for q in gv): continue
                near=[f"{p.GetParentFootprint().GetReference()}-{p.GetNumber()}" for p in pads if p.GetNetCode()==g and p.IsOnLayer(l) and o.PointInside(p.GetPosition())]
                bb=o.BBox();best=None;cx,cy=bb.GetCenter().x,bb.GetCenter().y
                for x in range(bb.GetLeft(),bb.GetRight(),MM(.1)):
                    for y in range(bb.GetTop(),bb.GetBottom(),MM(.1)):
                        pt=pcbnew.VECTOR2I(x,y)
                        d=math.hypot(x-cx,y-cy)+(MM(20) if o.PointInside(pt) and pour(pt) else 0)
                        if (best is None or d<best[0]) and o.PointInside(pt) and not bad(pt,MM(.225),.14): best=(d,pt)
                if best:
                    v=pcbnew.PCB_VIA(b);v.SetPosition(best[1]);v.SetWidth(MM(.45));v.SetDrill(MM(.2));v.SetNetCode(g);v.SetLayerPair(pcbnew.F_Cu,pcbnew.B_Cu);b.Add(v);tr.append(v);gv.append(best[1]);holes.append((best[1],MM(.1)));add+=1
                    print("补孔",pour(best[1]),b.GetLayerName(l),near,round(best[1].x/1e6-100,2),round(best[1].y/1e6-150,2))
                else: fail.append((b.GetLayerName(l),near,round(cx/1e6-100,2),round(cy/1e6-150,2),round(o.Area()/1e12,2)))
    pcbnew.ZONE_FILLER(b).Fill(b.Zones());pcbnew.SaveBoard(fn,b,True);print("补",add,"个；没位置的：",fail);return add
if __name__=="__main__": run()
