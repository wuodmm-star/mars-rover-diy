"""大电流铜皮、过孔、线宽规则。place.py 之后运行。"""
import pcbnew,os,json
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));MM=pcbnew.FromMM
pro=f"{H}/rover_drive.kicad_pro";d=json.load(open(pro,encoding='utf8'))
def cls(n,w,c,p): return {"name":n,"clearance":c,"track_width":w,"via_diameter":.45,"via_drill":.2,"microvia_diameter":.3,"microvia_drill":.1,"diff_pair_width":.2,"diff_pair_gap":.25,"diff_pair_via_gap":.25,"wire_width":6,"bus_width":12,"line_style":0,"pcb_color":"rgba(0, 0, 0, 0.000)","schematic_color":"rgba(0, 0, 0, 0.000)","priority":p}
G=[f"/G{a}{k}{c}" for a in"HL" for k in"12" for c in"AB"];PW=["/VM"]
d["net_settings"]={"classes":[cls("Default",.15,.127,2147483647),cls("Gate",.25,.127,0),cls("Power",.4,.127,1)],"meta":{"version":4},"net_colors":None,"netclass_assignments":None,
 "netclass_patterns":[{"netclass":"Gate","pattern":n} for n in G]+[{"netclass":"Power","pattern":n} for n in PW]}
json.dump(d,open(pro,'w',encoding='utf8'),indent=2)
b=pcbnew.LoadBoard(f"{H}/rover_drive.kicad_pcb");N=b.GetNetsByName();V=lambda x,y:pcbnew.VECTOR2I(MM(float(x+100)),MM(float(y+150)))
F,I1,I2,B=pcbnew.F_Cu,pcbnew.In1_Cu,pcbnew.In2_Cu,pcbnew.B_Cu
def zone(net,L,pts,name,pri,clr=.2):
    z=pcbnew.ZONE(b);s=pcbnew.LSET();s.AddLayer(L);z.SetLayerSet(s);o=z.Outline();o.NewOutline()
    for p in pts: o.Append(V(*p))
    z.SetNet(N[net]);z.SetMinThickness(MM(.2));z.SetLocalClearance(MM(clr));z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL);z.SetZoneName(name);z.SetAssignedPriority(pri);b.Add(z)
def via(net,pts):
    for x,y in pts:
        v=pcbnew.PCB_VIA(b);v.SetPosition(V(x,y));v.SetWidth(MM(.5));v.SetDrill(MM(.3));v.SetNet(N[net]);v.SetLayerPair(F,B);v.SetLocked(True);b.Add(v)
gr=lambda xs,ys:[(x,y) for x in xs for y in ys]
zone("/VM",F,[(3,-39.2),(13.3,-39.2),(13.3,-44),(18,-44),(18,-39.2),(33.8,-39.2),(33.8,-33.1),(19.6,-33.1),(19.6,-15.9),(3.5,-15.9),(3.5,-20.6),(17.7,-20.6),(17.7,-33.1),(3,-33.1)],"PWR_VM_F",10)
zone("/VM",I2,[(13.3,-44),(18,-44),(18.3,-39),(19.4,-38),(19.4,-37),(15.2,-37),(13.3,-38.9)],"PWR_VM_I",10)
def M(n,x,xr,i2,vx):   # x..xr 铜皮左右；上管门极在右侧
    zone(n,F,[(x,-32),(xr-1.1,-32),(xr-1.1,-30.9),(xr,-30.9),(xr,-24.3),(x,-24.3)],"PWR"+n[1:]+"_F",11);zone(n,I2,i2,"PWR"+n[1:]+"_I",11);via(n,gr(vx,(-30.4,-29.6)))
M("/M1A",2.6,8.2,[(2.6,-44),(7.7,-44),(7.7,-36),(6.2,-34),(6.2,-29.1),(2.6,-29.1)],(3,3.9,4.8,5.7))
M("/M1B",12.5,17.1,[(8.4,-44),(12.6,-44),(12.6,-38.6),(16,-35.2),(16,-29.1),(14.3,-29.1),(14.3,-32.7),(8.4,-38.6)],(14.8,15.6))
M("/M2A",20.1,24.7,[(23.7,-44),(28.1,-44),(28.1,-38.6),(21.95,-32.4),(21.95,-29.1),(20.3,-29.1),(20.3,-35.2),(23.7,-38.6)],(20.7,21.5))
M("/M2B",29,33.6,[(28.7,-44),(34,-44),(34,-36),(32.5,-34.5),(32.5,-29.1),(31,-29.1),(31,-33.7),(28.7,-36)],(31.5,32.2))
zone("/SP1",F,[(-1.5,-27),(2.25,-27),(2.25,-23.9),(7.2,-23.9),(7.2,-22),(12.3,-22),(12.3,-23.9),(16,-23.9),(16,-20.95),(-1.5,-20.95)],"PWR_SP1",12)
zone("/SP2",F,[(38.2,-27),(34.4,-27),(34.4,-22),(32.6,-22),(32.6,-23.9),(28.8,-23.9),(28.8,-22),(23.7,-22),(23.7,-23.9),(19.95,-23.9),(19.95,-20.95),(38.2,-20.95)],"PWR_SP2",12)
zone("/VM",B,[(6.2,-36.3),(9.6,-36.3),(9.6,-33.1),(6.2,-33.1)],"PWR_VM_B1",12);zone("/VM",B,[(23.7,-36.3),(27.1,-36.3),(27.1,-33.1),(23.7,-33.1)],"PWR_VM_B2",12);via("/VM",gr((8.1,),(-36,-35.2,-34.4,-33.6))+gr((25.5,),(-35.6,-34.8,-34)));via("/GND",[(2.1,-35.1),(2.1,-34.3),(19.7,-35.1),(19.7,-34.3)])
zone("/VM",B,[(3.7,-20.7),(6.3,-20.7),(6.3,-17.3),(3.7,-17.3)],"PWR_VM_TVS",12);via("/VM",gr((4.2,5,5.8),(-20.3,))+gr((17.2,18,18.8),(-38.5,-37.8)))
via("/GND",gr((-.9,0,.9,1.7),(-34,-33.2))+gr((35,35.9,36.8,37.7),(-34,-33.2))+[(5.2,-10.9),(8.8,-10.9)]+[(4.2,-12.4),(5,-12.4),(5.8,-12.4)])
A=[(-2.2,-45.1),(38.9,-45.1),(38.9,2.6),(-2.2,2.6)]
zone("/GND",I1,A,"GND_I1",0)
for L,n in((F,"GND_F"),(B,"GND_B"),(I2,"GND_I2")): zone("/GND",L,A,n,0)
pcbnew.ZONE_FILLER(b).Fill(b.Zones());pcbnew.SaveBoard(f"{H}/rover_drive.kicad_pcb",b,True);print("铜皮",len(list(b.Zones())))
