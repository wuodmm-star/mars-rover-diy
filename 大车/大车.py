"""大车整车布局（第一版外形，还不是加工图）：长 1600、宽 1170、车顶 770、相机顶 945。唯一尺寸来源。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米"""
import importlib.util,os,math
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('small',os.path.join(H,'..','整车','整车.py'));q=importlib.util.module_from_spec(s);s.loader.exec_module(q)
box,cyl,add,cut,xzp=q.box,q.cyl,q.add,q.cut,q.xzp
R=203; W=165                           # 16x6.5-6 轮胎
WR=R
YW=502; XF,XR=597,-597                 # 轮子中心离车中线；前后转向轴
YR=300; YS=383                         # 悬挂梁、转向轴（=腿）离车中线
PX,PZ=-18,690; EX=432                  # 主转轴；前折角
P=40                                   # 悬挂的梁：4590 竖放；腿：4545；车身：3030
R2=math.sqrt(.5); SR=(EX-PX)*R2; JO=70
BX,BZ=PX+(SR-JO)*R2,PZ-(SR-JO)*R2      # 前中轮梁的关节
BW,X0,X1,Z0,Z1=215,-325,290,470,770    # 车身：半宽、前后、上下
DX,DZ,EYE,LY=-215,850,880,YR
def prof(ax,L,x,y,z,b=45):
    '''带槽型材：b=40 槽口 8，b=30 槽口 8；画成开槽的方条'''
    h=b/2;o=8.2 if b>30 else 6.2;C=[]
    for u,w in((1,0),(-1,0),(0,1),(0,-1)):
        for dep,wd in((b*.11,o),(b*.27,o*1.75)):
            a0=h-dep;c=(a0+h)/2 if wd==o else h-b*.11-(dep-b*.11)/2;t=(h-a0+1) if wd==o else dep-b*.11
            C.append((u*c,w*c,t if u else wd,t if w else wd))
    B=[box(-L/2,L/2,-h,h,-h,h)]+[box(-L/2-1,L/2+1,a-ta/2,a+ta/2,c-tc/2,c+tc/2) for a,c,ta,tc in C]
    r={'x':'','y':' | rot(0, 0, 90)','z':' | rot(0, 90, 0)'}[ax]
    return f"(({cut(*B)}){r} | move({x}, {y}, {z}))"
p80=lambda ax,L,x,y,z: add(prof(ax,L,x,y,z+22.5),prof(ax,L,x,y,z-22.5))      # 4590 竖放
bg=lambda e:f"(({e}) | rot(0, -45, 0) | move({BX}, {YR}, {BZ}))"          # 原点=关节，X=梁往前上方
at=lambda e,x,y,z:f"(({e}) | move({x}, {y}, {z}))"
def wheel():
    n=20;h=W/2;L=[f"(box(17, {W*.47}, 20, at=(0, {y}, {R-9})) | rot(0, 0, {14 if y>0 else -14}) | rot(0, {i*360/n+d}, 0))" for i in range(n) for y,d in((W*.26,0),(-W*.26,9))]
    tyre=cut(cyl(R,W,'y',0,0,0,80)+' | bevel(outer_rim, 20, segs=3)',cyl(94,W+20,'y',0,0,0,64),*L)
    rim=add(cut(cyl(96,W-18,'y',0,0,0,64),cyl(84,W+20,'y',0,0,0,64)),cyl(82,W-46,'y',0,-8,0,64),cyl(52,20,'y',0,h-27,0,64),*[f"(cyl(9, 16, axis=y, segs=6, at=(0, {h-13}, 34)) | rot(0, {a}, 0))" for a in(45,135,225,315)])
    hub=add(cyl(76,10,'y',0,-h+11,0,64),cyl(24,16,'y',0,-h+1,0,48),cyl(12.5,60,'y',0,-h-30,0,48))      # 朝车里伸出的轴：直径 25 长 60
    return tyre,rim,hub
TY,RI,HU=wheel()
ED=72
def elbow_out(A,A2=150):               # 折角板外形（交点为原点，水平臂朝 -X）
    n=42*R2;d=A2*R2;f=math.radians;a=lambda L:[(ED*math.cos(f(k)),ED*math.sin(f(k))) for k in L]
    return [(-A,42),(-70,42)]+a(range(112,22,-10))+[(d+n,n-d),(d-n,-d-n)]+a((262,247,232))+[(-70,-42),(-A,-42)]
def elbow_holes(A,A2=150):             # M8，孔 9；对着 4590 的两条槽。大折角板最外两排和关节侧板共用螺栓
    return [(-A+20,w) for w in(22.5,-22.5)]+[(-86 if A>150 else -68,w) for w in(22.5,-22.5)]+[(u*R2+w*R2,-u*R2+w*R2) for u in((88,SR-JO-118,SR-JO-90) if A>150 else (88,A2-20)) for w in(22.5,-22.5)]
def elbow(A,s,A2=150,tube=False):      # 5 毫米钢板
    y=(22.5,27.5) if s>0 else (-27.5,-22.5)
    return cut(xzp(elbow_out(A,A2),*y),*[cyl(4.5,80,'y',x,0,z,20) for x,z in elbow_holes(A,A2)],cyl(44.8 if tube else 30,80,'y',0,0,0,64))
# 关节侧板：5 毫米钢板 2 片夹住斜短梁；原点=关节，Z=朝主转轴
FORK=[(-36,146),(36,146),(42,92),(104,46),(104,6),(46,-22),(30,-78),(-30,-78),(-46,-22),(-104,6),(-104,46),(-42,92)]
AR2=SR-JO-77                           # 大折角板斜臂长
PACK=[(-41,79),(41,79),(41,132),(-41,132)]                                  # 折角板和关节侧板之间的 5 毫米垫板（关节坐标）
def fork_holes():
    return [(w,z) for z in(118,90) for w in(22.5,-22.5)]+[(88,23),(-88,23)]        # 上面 4 颗夹梁，最下两颗是限位销
CZ=(-64,-160)                          # 两个带座轴承 UCFL207 的安装面高度基准（离梁中心）
ZP=CZ[0]+19                            # 上轴承板的上表面；转向电机座板再高 24（板上焊 3 个 M8×24 长螺母）
ZM=ZP+29                               # 转向电机安装面（座板 5 毫米的上表面）；电机轴朝下
HEAD=[(-88,-33),(88,-33),(88,105),(52,132),(-52,132),(-88,105)]              # 转向头轴承板外形（相对梁中心）
O=YS-YR
M6=[(25.4,0),(-12.7,22),(-12.7,-22)]   # GW6280 的 3 个 M6，两两 44；(朝机身侧偏, 沿机身反方向)
MSEAT=[(-58,O-36),(48,O-40),(50,O+38),(-24,O+42),(-58,O-8)]       # 转向电机座板
MPOST=[(-46,O-24),(36,O-28),(38,O+26)]                            # 长螺母位置（避开电机机身，扳手够得着）；座板用 3 颗 M8×16 从上往下拧
AXP=[(-74,-32),(18,-34),(34,-18),(34,18),(18,34),(-18,62),(-18,128),(-74,128)]     # 轮轴夹板：原点=轮轴，型材中心在 x=-46
AXH=[(-46,0),(-46,50),(-46,105)]
TOPP=[(-76,-42),(40,-42),(40,42),(-76,42)]                                   # 腿顶板（x, y 离转向轴）
SPC=[(-15,-42),(15,-42),(15,42),(-15,42)]                                   # 转向头背板和梁之间的垫片；前面靠里那颗由折角板代替
def ucfl(P_,h,rr,z,k,ax='z'):          # 带座轴承示意：P_=(半长,半宽)
    a,c=P_;return add(f"({xyp([(-a,-14),(-c,-c),(c,-c),(a,-14),(a,14),(c,c),(-c,c),(-a,14)],*sorted((z,z+k*14)))})",cyl(rr,h,'z',0,0,z+k*h/2,48))
def corner():                          # 转向头。原点=梁中心、转向轴 x；电机平躺，机身朝车中间、偏向外侧
    o=O;off=lambda e:f"(({e}) | move(0, {o}, 0))"
    pl=lambda z,ex=():cut(xyp(HEAD,z,z+5),cyl(20,20,'z',0,o,z,40),*[cyl(7.5,20,'z',x,o,z,24) for x in(65,-65)],*[cyl(4.5,20,'z',x,y,z,20) for x,y in ex])
    fix=[(add(pl(ZP-5),pl(CZ[1]-6),cut(box(-60,60,-33,-28,CZ[1]-6,42),cyl(35,30,'y',0,-30,-90,48))),'steel'),
      (add(off(ucfl((80,46),34,30,ZP-5,-1)),off(ucfl((80,46),34,30,CZ[1]-1,1))),'blue'),
      (add(cut(xyp(MSEAT,ZM-5,ZM),cyl(13,30,'z',0,o,ZM,40),*[cyl(3.3,30,'z',-b_,o+a,ZM,20) for a,b_ in M6],*[cyl(4.5,30,'z',x,y,ZM,20) for x,y in MPOST]),*[cyl(7.5,24,'z',x,y,ZP+12,6) for x,y in MPOST]),'steel')]
    mot=add(cyl(36,42,'z',0,o,ZM+31,48),*[cyl(8,14,'z',-b_,o+a,ZM+7,20) for a,b_ in M6],cyl(31,104,'x',-88,o+35,ZM+35,48)+" | bevel(outer_rim, 6, segs=2)",cyl(14,60,'x',-12,o+35,ZM+35,32))
    fix.append((mot,'blue'))
    zt=CZ[1]-24
    leg=[(add(cyl(17.5,ZM-5-3-zt,'z',0,o,(ZM-8+zt)/2,40),off(xyp(TOPP,zt-8,zt)),*[cut(box(-76,-16,*sorted((o+k*22.5,o+k*28.5)),zt-118,zt-8),*[cyl(4.5,20,'y',-46,o+k*25,z_,20) for z_ in(zt-30,zt-96)]) for k in(1,-1)]),'steel')]
    return fix,leg
xyp=lambda P_,z0,z1:f"extrude2d([{', '.join(f'({round(a,2)}, {round(b,2)})' for a,b in P_)}], {z0}, {z1})"
DA=round(SR-JO-136)                    # 往下斜的短梁长
MA=((0-BX)+(R-BZ))*R2                 # 中轮轴在斜梁方向上离关节多远
LO=MA+20
def axle_plate(y0,y1): return cut(xzp(AXP,y0,y1),cyl(12.6,300,'y',0,YS,0,40),box(-4.1,4.1,0,900,0,15.9),*[cyl(4.5,300,'y',x,YS,z,20) for x,z in AXH])
def axle_pair(): return add(axle_plate(YS+22.5,YS+30.5),axle_plate(YS-30.5,YS-22.5),cut(cyl(22,15,'y',0,YS+4,0,40),cyl(12.6,30,'y',0,YS+4,0,40)))      # 两片 8 毫米夹板 + 25 的抱紧环
BOF=((0-(-(PZ-R)+EX))*-R2)             # 斜梁中心线离中轮轴的垂距
MBP=[(-84,26),(8,26),(8,126),(-84,126)]                                       # 中轮支架贴梁的板（夹板坐标）
def mid():                             # 中轮支架：夹板坐标 x 斜向后上、z 顺着斜梁
    A=cut(xzp(MBP,YR+22.5,YR+28.5),*[cyl(4.5,30,'y',BOF+w,YR+25,z,20) for w in(22.5,-22.5) for z in(46,106)])
    return add(axle_pair(),A,*[box(x,x+6,YR+28.5,YS-30.5,28,124) for x in(-72,-26)])
SAD=[(-50,-114),(50,-114),(50,-42),(29,20),(18,29),(-18,29),(-29,20),(-50,-42)]     # 关节座侧板（关节坐标），焊在 42x6 管上
SADH=[(x,z) for x in(35,-35) for z in(22.5-JO,-22.5-JO)]
LEV=[(-56,-26),(-26,-56),(26,-56),(56,-26),(58,20),(38,48),(17,EYE-PZ+2),(8,EYE-PZ+16),(-8,EYE-PZ+16),(-17,EYE-PZ+2),(-38,48),(-58,20)]     # 立臂
PLT=[(-82,-105),(82,-105),(82,70),(-82,70)];PLH=[(x,z) for x in(65,-65) for z in(-90,-45,5,55)]      # 主转轴座板
def groups():
    g={k:[] for k in('body','pan','bar','rocker','bogie','steer_f','steer_r')}
    fix,leg=corner()
    for w,x,par,m in(('f',XF,'bogie',1),('r',XR,'rocker',-1)):
        T=f" | scale({m}, 1, 1) | move({x}, {YR}, {PZ})"
        for e,c in fix: g[par].append((f"({e}{T})",c))
        for x_ in((44,) if m>0 else (44,-44)): g[par].append((f"({cut(xzp(SPC,-28,-23),*[cyl(4.5,30,'y',0,-25,z_,20) for z_ in(22.5,-22.5)])} | move({x_}, 0, 0){T})",'steel'))      # 5 毫米垫片
        S='steer_'+w
        for e,c in leg: g[S].append((f"({e}{T})",c))
        zt=PZ+CZ[1]-33;lb=R-25;g[S]+=[(prof('z',zt-lb,x-m*46,YS,(zt+lb)/2),'alu'),(f"({axle_pair()} | scale({m}, 1, 1) | move({x}, 0, {R}))",'steel')]
        g[S]+=[(at(e,x,YW,R),c) for e,c in((TY,'rubber'),(RI,'steel'),(HU,'black'))]
    # 后摇臂
    a,b=XR-55,PX-60;g['rocker']+=[(p80('x',b-a,(a+b)/2,YR,PZ),'alu'),(at(elbow(210,1,AR2,True),PX,YR,PZ),'steel'),(at(elbow(210,-1,AR2,True),PX,YR,PZ),'steel')]
    g['rocker'].append((f"({p80('x',DA,DA/2+60,0,0)} | rot(0, 45, 0) | move({PX}, {YR}, {PZ}))",'alu'))
    g['rocker'].append((cut(cyl(44.5,105,'y',PX,YR-7.5,PZ,64),cyl(20.2,120,'y',PX,YR-7.5,PZ,64)),'steel'))
    g['rocker'].append((at(cut(xzp(LEV,-5,5),cyl(44.8,30,'y',0,0,0,64),cyl(5.1,30,'y',0,0,EYE-PZ,24)),PX,YR,PZ),'blue'))
    f=cut(xzp(FORK,-2.5,2.5),cyl(17,20,'y',0,0,0,40),*[cyl(4.5,20,'y',x,0,z,20) for x,z in fork_holes()],*[cyl(7.5,20,'y',0,0,z,20) for z in(58.5,-58.5)])
    for y in(35,-35): g['rocker'].append((bg(at(f,0,y,0)),'orange'))
    for y in(30,-30): g['rocker'].append((bg(at(cut(xzp(PACK,-2.5,2.5),*[cyl(4.5,20,'y',x,0,z,20) for x,z in fork_holes()[:4]]),0,y,0)),'steel'))
    g['rocker'].append((bg(add(*[cyl(8,66,'y',x,0,23,32) for x in(88,-88)])),'steel'))          # 限位销外套 16 毫米套管
    g['rocker'].append((cyl(15,152,'y',BX,YR,BZ,40),'steel'));u6=ucfl((74,40),36,25,0,1);g['rocker'].append((bg(add(f"(({u6}) | rot(0, 0, 90) | rot(-90, 0, 0) | move(0, 38, 0))",f"(({u6}) | rot(0, 0, 90) | rot(90, 0, 0) | move(0, -38, 0))")),'blue'))
    # 前中摇臂：斜梁
    lo,hi=LO,SR-52;g['bogie']+=[(bg(p80('x',hi-lo,(lo+hi)/2,0,-JO)),'alu'),(bg(cut(add(cyl(21,60,'y',0,0,0,48),*[xzp(SAD,*yy) for yy in((22.5,27.5),(-27.5,-22.5))]),cyl(15.1,90,'y',0,0,0,40),*[cyl(4.5,90,'y',x,0,z,20) for x,z in SADH])),'steel')]
    mir=lambda e:f"({e} | scale(-1, 1, 1) | move({EX}, {YR}, {PZ}))"
    g['bogie']+=[(mir(elbow(141,s)),'steel') for s in(1,-1)]
    a,b=EX+52,XF+48;g['bogie'].append((p80('x',b-a,(a+b)/2,YR,PZ),'alu'))
    g['bogie']+=[(f"(({mid()}) | rot(0, 45, 0) | move(0, 0, {R}))",'steel'),(f"(({prof('z',135,-46,YS,42.5)}) | rot(0, 45, 0) | move(0, 0, {R}))",'alu')]
    g['bogie']+=[(at(e,0,YW,R),c) for e,c in((TY,'rubber'),(RI,'steel'),(HU,'black'))]
    # 车身：3030 骨架 + 面板 + 里面的东西
    B=g['body'];h=15
    for y in(1,-1):
        for z in(Z0+h,Z1-h): B.append((prof('x',X1-X0,(X0+X1)/2,y*(BW-h),z,30),'alu'))
        for x in(X0+h,PX-65,PX+65,X1-h): B.append((prof('z',Z1-Z0-60,x,y*(BW-h),(Z0+Z1)/2,30),'alu'))
        B.append((f"({at(cut(xzp(PLT,BW,BW+6),cyl(20.2,900,'y',0,0,0,48),*[cyl(3.5,900,'y',x,0,z,16) for x,z in PLH]),PX,0,PZ)}"+(' | scale(1, -1, 1)' if y<0 else '')+')','steel'))
    B.append((cut(cyl(20,2*(YR+58),'y',PX,0,PZ,48),cyl(12,2*(YR+62),'y',PX,0,PZ,40)),'steel'))
    for x,z in((X0+h,Z0+h),(X1-h,Z0+h),(X0+h,Z1-h),(X1-h,Z1-h),(PX,Z0+h),(DX-45,Z1-h),(DX+45,Z1-h)): B.append((prof('y',2*BW-60,x,0,z,30),'alu'))
    B+=[(box(95,205,-150,150,Z0+34,Z0+160),'red'),(box(-20,80,-90,90,Z0+34,Z0+90),'black'),(box(-235,-60,-140,140,Z0+34,Z0+60),'pcb')]     # 电池、电脑、驱动器
    B+=[(cut(box(DX-65,DX+65,-80,80,Z1+4,Z1+9),cyl(15,30,'z',DX,0,Z1+6,32)),'steel'),(f"(({ucfl((66,36),32,24,0,1)}) | rot(0, 0, 90) | move({DX}, 0, {Z1+9}))",'blue')]
    cx=X1-40;B+=[(xzp([(cx-34,Z1+4),(cx+34,Z1+4),(cx+20,Z1+115),(cx-20,Z1+115)],-26,26),'orange')]
    for t in(35,-35): B.append((f"(box(26, 170, 56, at=(18, 0, 0)) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, {Z1+143}))",'orange'));B+=[(f"(cyl(15, 8, axis=x, segs=40, at=(34, {d}, 0)) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, {Z1+143}))",'black') for d in(50,-50)]
    c=3;pn=g['pan'];pn+=[(box(X0,X1,s_*BW if s_>0 else -BW-c,BW+c if s_>0 else -BW,Z0,Z1),'teal') for s_ in(1,-1)]
    pn[0]=(cut(pn[0][0],box(PX-84,PX+84,BW-20,BW+20,PZ-107,PZ+72)),'teal');pn[1]=(cut(pn[1][0],box(PX-84,PX+84,-BW-20,-BW+20,PZ-107,PZ+72)),'teal')
    pn+=[(box(X1,X1+c,-BW-c,BW+c,Z0,Z1),'teal'),(box(X0-c,X0,-BW-c,BW+c,Z0,Z1),'teal'),(box(X0-c,X1+c,-BW-c,BW+c,Z1,Z1+4),'teal'),(box(X0,X1,-BW,BW,Z0-4,Z0),'teal')]
    g['bar']+=[(prof('y',2*LY+30,DX,0,DZ,30),'alu'),(add(cyl(12.5,46,'z',DX,0,DZ-43,32),box(DX-25,DX+25,-60,60,DZ-20,DZ-15)),'red')]
    return g
if __name__=='__main__':
    n=0
    for k,v in groups().items(): print(k,len(v))
    m4=(-60+PX-(XR-55))+DA+(SR-52-LO)+(XF+48-EX-52)+2*(PZ+CZ[1]-33-R+25);m8=m4-2*(PZ+CZ[1]-33-R+25);print('长度 后梁%d 斜梁%d 前短梁%d 斜短梁%d 腿%d'%(-60+PX-(XR-55),SR-52-LO,XF+48-EX-52,DA,PZ+CZ[1]-33-R+25));print('4590 全车米',round(2*m8/1000,2),'4545 腿 米',round(4*(PZ+CZ[1]-33-R+25)/1000,2))
    m3=4*(X1-X0)+8*(Z1-Z0-60)+6*(2*BW-60)+2*LY+30;print('3030 米',m3/1000)
