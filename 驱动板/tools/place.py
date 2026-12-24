"""摆元件：外形、安装孔、插针照官方插座；功率件手动，其余按连线远近自动。坐标 = 官方封装坐标 + (100,150)。"""
import os,sys,math,numpy as np,pcbnew
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)));import kisx
H=os.path.dirname(os.path.dirname(os.path.abspath(__file__)));LIB="F:/kicard/share/kicad/footprints/";MM=pcbnew.FromMM
OX,OY=100,150;X0,Y0,X1,Y1=-2.49,-45.39,39.17,2.87
V=lambda x,y:pcbnew.VECTOR2I(MM(float(x+OX)),MM(float(y+OY)))
net=kisx.parse(open(f"{H}/rover_drive.net",encoding="utf-8").read())
pn={}
for n in kisx.find(kisx.find1(net,"nets"),"net"):
    for d in kisx.find(n,"node"): pn[(kisx.find1(d,"ref")[1],kisx.find1(d,"pin")[1])]=kisx.find1(n,"name")[1]
b=pcbnew.CreateEmptyBoard();b.SetCopperLayerCount(4);N={};F={}
def gn(s):
    if s not in N: N[s]=pcbnew.NETINFO_ITEM(b,s);b.Add(N[s])
    return N[s]
for c in kisx.find(kisx.find1(net,"components"),"comp"):
    r=kisx.find1(c,"ref")[1];l,n=kisx.find1(c,"footprint")[1].split(":")
    f=pcbnew.FootprintLoad(f"{H}/rover_drive.pretty" if l=="rover_drive" else LIB+l+".pretty",n);assert f,(l,n)
    f.SetReference(r);f.SetValue(kisx.find1(c,"value")[1])
    for p in f.Pads():
        k=pn.get((r,p.GetNumber()))
        if k: p.SetNet(gn(k))
    b.Add(f);F[r]=f
def put(r,x,y,rot=0,bot=False):
    f=F[r];f.SetPosition(V(x,y))
    if bot!=f.IsFlipped(): f.Flip(f.GetPosition(),pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    f.SetOrientationDegrees(rot)
def box(f):
    q=f.GetCourtyard(pcbnew.B_CrtYd if f.IsFlipped() else pcbnew.F_CrtYd).BBox()
    if q.GetWidth()==0: q=f.GetBoundingBox(False)
    return q.GetLeft()/1e6-OX,q.GetTop()/1e6-OY,q.GetRight()/1e6-OX,q.GetBottom()/1e6-OY
tht=lambda f:any(p.GetDrillSizeX()>0 and p.GetNumber()!='' and p.GetAttribute()==pcbnew.PAD_ATTRIB_PTH and p.GetSize().x>MM(.9) for p in f.Pads())
fix=set()
def fx(r,*a): put(r,*a);fix.add(r)
fx("J1",0,0)
for i in range(6): fx(f"W{i+1}",5.3+5.17*i,-41.6)
xs=[5.9,14.8,22.4,31.3]                # 中间留给背面芯片的散热过孔
for i,q in enumerate(("Q1","Q3","Q5","Q7")): fx(q,xs[i],-34.3,90)      # 上管
for i,q in enumerate(("Q2","Q4","Q6","Q8")): fx(q,xs[i],-25.7,90)      # 下管
fx("R1",0.4,-28.5,90);fx([r for r in F if r[0]=="R" and F[r].GetValue()=="20m 2W" and r!="R1"][0],36.2,-28.5,90)
fx("C101",7,-14.6,270);fx("C102",16.3,-14.6,270)
fx("D1",5,-16.4,int(os.environ.get("DR","270")),True)
fx("U1",10.2,float(os.environ.get("DY","-28.5")),180,True);fx("U2",26.9,float(os.environ.get("DY","-28.5")),180,True);fx("U3",float(os.environ.get("UX","18.35")),float(os.environ.get("UY","-14.5")),int(os.environ.get("UR","0")),True)
# 驱动芯片周围的小件：按引脚顺序手工摆（手册推荐布局），两颗相同，2 号整体右移 16.7
def pick(nets,val=None):
    r=[r for r in F if r[0] in "RC" and r not in fix and {p.GetNetname() for p in F[r].Pads()}=={"/"+n for n in nets} and (val is None or F[r].GetValue().startswith(val))]
    return sorted(r,key=lambda s:int(s[1:]))[0]
def two(r,x,y,rot,net):      # net 那一端朝上 / 朝左
    fx(r,x,y,rot,True);a=[p.GetPosition() for p in F[r].Pads() if p.GetNetname()=="/"+net][0];b_=[p.GetPosition() for p in F[r].Pads() if p.GetNetname()!="/"+net][0]
    if (a.y>b_.y+1000) if rot in(90,270) else (a.x>b_.x+1000): put(r,x,y,(rot+180)%360,True)
for k,d in((1,0),(2,16.7)):
    two(pick(("VM","GND"),"10u"),10.6 if k==1 else 28.1,-34.7,0,"VM");two(pick(("VM","GND"),"10u"),5.2 if k==1 else 22.7,-34.7,0,"GND")
    two(pick((f"VCP{k}","VM")),13.6+d,-30.4,90,"VM");two(pick((f"CPH{k}",f"CPL{k}")),13.6+d,-27.6,90,f"CPH{k}")
    two(pick(("VM","GND"),"100n"),12.5+d,-32.2,90,"GND")
    two(pick((f"AVDD{k}","GND")),11.75+d,-23.9,90,f"AVDD{k}");two(pick(("3V3" if k==1 else "DVDD2","GND"),"1u"),10.3+d,-23.9,90,"3V3" if k==1 else "DVDD2")
    two(pick((f"IDRV{k}","GND")),8.95+d,-24.9,90,f"IDRV{k}")
    two(pick((f"WAKE{k}","GND")),7.5+d,-24.9,90,f"WAKE{k}");two(pick(("VM",f"WAKE{k}")),7.5+d,-21.75,90,f"WAKE{k}")
RES=.1;NX,NY=int((X1-X0)/RES),int((Y1-Y0)/RES);free={s:np.zeros((NY,NX),bool) for s in(0,1)}
for s in free: free[s][5:-5,5:-5]=True
def mark(bx,ss,m=.1):
    a,c,d,e=[int(math.floor((v-o)/RES)) for v,o in((bx[0]-m,X0),(bx[1]-m,Y0),(bx[2]+m,X0),(bx[3]+m,Y0))]
    for s in ss: free[s][max(c,0):max(e+1,0),max(a,0):max(d+1,0)]=False
for x in(0,36.449):
    for y in(0,-42.545): mark((x-2.6,y-2.6,x+2.6,y+2.6),(0,1))
for r in fix: mark(box(F[r]) if r!="J1" else (5.5,-7.1,31,.6),(0,1) if tht(F[r]) else (int(F[r].IsFlipped()),))
mark((-2.4,-45,39,-20.9),(0,));mark((-2.4,-21,20,-15.9),(0,))
for q in((2.6,-30.8,6.1,-29.2),(14.4,-30.8,16,-29.2),(20.3,-30.8,21.9,-29.2),(31,-30.8,32.6,-29.2),(7.6,-36.4,8.6,-33),(25,-36.4,26.1,-33),(12.9,-35.9,13.6,-34.3),(30.2,-35.9,30.9,-34.3),(1.7,-35.5,2.5,-33.8),(19.3,-35.5,20.1,-33.8),(3.7,-20.8,6.3,-19.6),(3.7,-13.2,6.3,-11.6),(16.6,-39,19.4,-37.4),(-1.4,-34.4,2,-32.8),(34.7,-34.4,38,-32.8),(4.8,-11.3,5.6,-10.5),(8.4,-11.3,9.2,-10.5),(6.2,-32.6,8.2,-21.5),(21.9,-32.6,24.9,-21.5)): mark(q,(1,))   # 最后两块：控制线通道      # 散热过孔处正面不放东西
GAP=float(os.environ.get("GAP",".3"))
for r in("U1","U2","U3"): mark(box(F[r]),(1,),float(os.environ.get("UGAP",".5")))
REF0={s:free[s].copy() for s in free}
SK={"/GND","/3V3","/VM"};done=set(fix);bad=[]
near={}
P=lambda r:{p.GetNetname() for p in F[r].Pads()}
u=lambda r:F[r].GetPosition()
vm=[r for r in sorted(F,key=lambda s:(s[0],int(''.join(ch for ch in s if ch.isdigit()) or 0))) if r[0]=="C" and r not in fix and P(r)=={"/VM","/GND"}]
for i,r in enumerate(vm): near[r]="U1" if i<len(vm)/2 else "U2"
for r in F:
    if r[0]=="C" and P(r)=={"/3V3","/GND"}: near[r]="U3"
near[[r for r in F if near.get(r)=="U3"][0]]="U1"
near.update({"D1":"C102","J2":"U3"})
def lk(r): return 10*(near.get(r) in done)+sum(len((P(r)-SK-{""})&P(q)) for q in done)
while len(done)+len(bad)<len(F):
    r=max((r for r in F if r not in done and r not in bad),key=lambda r:(lk(r),(box(F[r])[2]-box(F[r])[0])*(box(F[r])[3]-box(F[r])[1])))
    best=None;f=F[r]
    tg=[]
    for p in f.Pads():
        k=p.GetNetname()
        if k and k not in SK:
            q=[(t.GetPosition().x/1e6-OX,t.GetPosition().y/1e6-OY) for g in done for t in F[g].Pads() if t.GetNetname()==k]
            if q: tg.append(np.array(q))
    if near.get(r) in done: q=u(near[r]);tg+= [np.array([[q.x/1e6-OX,q.y/1e6-OY]])]*3
    for bot in(True,False):
        for rot in(0,90):
            put(r,15,-15,rot,bot);bx=box(f);w,h=(bx[2]-bx[0])/2+.05,(bx[3]-bx[1])/2+.05;ox,oy=(bx[0]+bx[2])/2-15,(bx[1]+bx[3])/2+15
            oc=~free[int(bot)]|(~free[int(not bot)] if tht(f) else False)
            I=np.zeros((NY+1,NX+1),int);I[1:,1:]=oc.cumsum(0).cumsum(1);a,c=math.ceil(w/RES),math.ceil(h/RES)
            IX,IY=np.meshgrid(np.arange(a,NX-a),np.arange(c,NY-c));s=I[IY+c,IX+a]-I[IY-c,IX+a]-I[IY+c,IX-a]+I[IY-c,IX-a]
            if not(s==0).any(): continue
            cx,cy=X0+IX*RES,Y0+IY*RES;co=np.zeros(cx.shape)
            for q in tg: co+=np.min([np.hypot(cx-x,cy-y) for x,y in q],0)
            if not tg: co+=.1*np.hypot(cx-18,cy+20)
            if not bot: co+=3
            co[s!=0]=1e9;i=np.unravel_index(co.argmin(),co.shape)
            if best is None or co[i]<best[0]: best=(co[i],cx[i]-ox,cy[i]-oy,rot,bot)
    if best is None: bad.append(r);put(r,60,-20,0,False);continue
    put(r,*best[1:]);mark(box(f),(0,1) if tht(f) else (int(best[4]),),GAP);done.add(r)
# 反复拿起、重放：此时所有连线两头都在，位置更准
mov=[r for r in F if r not in fix and r not in bad];ref0=REF0
def bb(r): return box(F[r])
def rects(skip):
    o={0:[],1:[]}
    for r in mov:
        if r!=skip:
            q=bb(r)
            for s in((0,1) if tht(F[r]) else (int(F[r].IsFlipped()),)): o[s].append(q)
    return o
def pull(r,cx,cy):   # 每个焊盘到同网最近焊盘的距离
    c=np.zeros(cx.shape);f=F[r]
    for p in f.Pads():
        k=p.GetNetname()
        if not k or k in SK: continue
        q=[(t.GetPosition().x/1e6-OX,t.GetPosition().y/1e6-OY) for g in F if g!=r for t in F[g].Pads() if t.GetNetname()==k]
        if q:
            dx,dy=p.GetPosition().x/1e6-OX-15,p.GetPosition().y/1e6-OY+15;d=np.sort(np.array([np.hypot(cx+dx-x,cy+dy-y) for x,y in q]),0);c+=d[0]+(.35*d[1] if len(q)>1 else 0)
    if r in near: q=u(near[r]);c+=1.5*np.hypot(cx-(q.x/1e6-OX),cy-(q.y/1e6-OY))
    return c
for pas in range(int(os.environ.get("PASS","3"))):
    tot=0
    for r in sorted(mov,key=lambda r:-(bb(r)[2]-bb(r)[0])*(bb(r)[3]-bb(r)[1])):
        f=F[r];old=(f.GetPosition().x/1e6-OX,f.GetPosition().y/1e6-OY,f.GetOrientationDegrees(),f.IsFlipped());fr={s:ref0[s].copy() for s in(0,1)}
        for s,l in rects(r).items():
            for q in l:
                a_,c_,d_,e_=[int(math.floor((v-o)/RES)) for v,o in((q[0]-GAP,X0),(q[1]-GAP,Y0),(q[2]+GAP,X0),(q[3]+GAP,Y0))];fr[s][max(c_,0):max(e_+1,0),max(a_,0):max(d_+1,0)]=False
        best=None
        for bot in(True,False):
            for rot in(0,90,180,270):
                put(r,15,-15,rot,bot);q=box(f);w,h=(q[2]-q[0])/2+.05,(q[3]-q[1])/2+.05;ox,oy=(q[0]+q[2])/2-15,(q[1]+q[3])/2+15
                oc=~fr[int(bot)]|(~fr[int(not bot)] if tht(f) else False);I=np.zeros((NY+1,NX+1),int);I[1:,1:]=oc.cumsum(0).cumsum(1);a_,c_=math.ceil(w/RES),math.ceil(h/RES)
                IX,IY=np.meshgrid(np.arange(a_,NX-a_,2),np.arange(c_,NY-c_,2));z=I[IY+c_,IX+a_]-I[IY-c_,IX+a_]-I[IY+c_,IX-a_]+I[IY-c_,IX-a_]
                if not (z==0).any(): continue
                px,py=X0+IX*RES-ox,Y0+IY*RES-oy;co=pull(r,px,py)+(0 if bot else 3);co[z!=0]=1e9;i=np.unravel_index(co.argmin(),co.shape)
                if best is None or co[i]<best[0]: best=(co[i],px[i],py[i],rot,bot)
        if best: put(r,*best[1:]);tot+=best[0]
        else: put(r,*old)
    print("第",pas+1,"轮",round(tot))
q=[(X0,Y0),(X1,Y0),(X1,Y1),(X0,Y1)]
for a,c in zip(q,q[1:]+q[:1]):
    s=pcbnew.PCB_SHAPE(b);s.SetShape(pcbnew.SHAPE_T_SEGMENT);s.SetLayer(pcbnew.Edge_Cuts);s.SetStart(V(*a));s.SetEnd(V(*c));s.SetWidth(MM(.1));b.Add(s)
ds=b.GetDesignSettings();ds.SetBoardThickness(MM(1.6));ds.m_MinThroughDrill=MM(.2);ds.m_ViasMinSize=MM(.4);ds.m_SolderMaskMinWidth=0
pcbnew.SaveBoard(os.environ.get("OUT",f"{H}/rover_drive.kicad_pcb"),b)
print("放下",len(done),"/",len(F),"放不下",bad,"剩余面积",[round(free[s].sum()*RES**2) for s in(0,1)])
print("背面",sum(F[r].IsFlipped() for r in F),"正面",sum(not F[r].IsFlipped() for r in F))
