"""大车整车布局（第一版外形，还不是加工图）：长 1300、宽 950、高 800。唯一尺寸来源。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米"""
import importlib.util,os,math
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('small',os.path.join(H,'..','整车','整车.py'));q=importlib.util.module_from_spec(s);s.loader.exec_module(q)
box,cyl,add,cut,xzp=q.box,q.cyl,q.add,q.cut,q.xzp
R=165; W=130                           # 13x5.00-6 轮胎
WR=R
YW=410; XF,XR=485,-485                 # 轮子中心离车中线；前后转向轴
YR=225; YS=285                         # 悬挂梁、转向轴（=腿）离车中线
PX,PZ=-15,560; EX=350                  # 主转轴；前折角
P=40                                   # 悬挂的梁：4080 竖放；腿：4040；车身：3030
R2=math.sqrt(.5); SR=(EX-PX)*R2; JO=64
BX,BZ=PX+(SR-JO)*R2,PZ-(SR-JO)*R2      # 前中轮梁的关节
BW,X0,X1,Z0,Z1=190,-265,235,380,625    # 车身：半宽、前后、上下
DX,DZ,EYE,LY=-175,705,735,YR
def prof(ax,L,x,y,z,b=40):
    '''带槽型材：b=40 槽口 8，b=30 槽口 8；画成开槽的方条'''
    h=b/2;o=8.2 if b>30 else 6.2;C=[]
    for u,w in((1,0),(-1,0),(0,1),(0,-1)):
        for dep,wd in((b*.11,o),(b*.27,o*1.75)):
            a0=h-dep;c=(a0+h)/2 if wd==o else h-b*.11-(dep-b*.11)/2;t=(h-a0+1) if wd==o else dep-b*.11
            C.append((u*c,w*c,t if u else wd,t if w else wd))
    B=[box(-L/2,L/2,-h,h,-h,h)]+[box(-L/2-1,L/2+1,a-ta/2,a+ta/2,c-tc/2,c+tc/2) for a,c,ta,tc in C]
    r={'x':'','y':' | rot(0, 0, 90)','z':' | rot(0, 90, 0)'}[ax]
    return f"(({cut(*B)}){r} | move({x}, {y}, {z}))"
p80=lambda ax,L,x,y,z: add(prof(ax,L,x,y,z+20),prof(ax,L,x,y,z-20))      # 4080 竖放
bg=lambda e:f"(({e}) | rot(0, -45, 0) | move({BX}, {YR}, {BZ}))"          # 原点=关节，X=梁往前上方
at=lambda e,x,y,z:f"(({e}) | move({x}, {y}, {z}))"
def wheel():
    n=18;L=[f"(box(15, 60, 18, at=(0, {y}, 157)) | rot(0, 0, {14 if y>0 else -14}) | rot(0, {i*360/n+d}, 0))" for i in range(n) for y,d in((33,0),(-33,10))]
    tyre=cut(cyl(R,W,'y',0,0,0,80)+' | bevel(outer_rim, 16, segs=3)',cyl(92,W+20,'y',0,0,0,64),*L)
    rim=add(cut(cyl(94,112,'y',0,0,0,64),cyl(82,130,'y',0,0,0,64)),cyl(80,84,'y',0,-8,0,64),cyl(52,20,'y',0,38,0,64),*[f"(cyl(9, 16, axis=y, segs=6, at=(0, 52, 34)) | rot(0, {a}, 0))" for a in(45,135,225,315)])
    hub=add(cyl(76,10,'y',0,-54,0,64),cyl(24,16,'y',0,-64,0,48),cyl(12.5,60,'y',0,-95,0,48))      # 朝车里伸出的轴：直径 25 长 60
    return tyre,rim,hub
TY,RI,HU=wheel()
def elbow(A,s,A2=150):                 # 折角钢板，5 毫米：中间圆盘，两臂 76 宽，每臂 4 颗 M8
    n=38*R2;d=A2*R2;f=math.radians;D=72
    pts=[(-A,38),(-70,38)]+[(D*math.cos(f(q_)),D*math.sin(f(q_))) for q_ in range(112,22,-10)]+[(d+n,n-d),(d-n,-d-n)]+[(D*math.cos(f(q_)),D*math.sin(f(q_))) for q_ in(262,247,232)]+[(-70,-38),(-A,-38)]
    y=(20,25) if s>0 else (-25,-20);H=[(-A+20,20),(-A+20,-20),(-86,20),(-86,-20)]+[(u*R2+w*R2,-u*R2+w*R2) for u in(88,A2-20) for w in(20,-20)]
    return cut(xzp(pts,*y),*[cyl(4.2,80,'y',x,0,z,20) for x,z in H])
CZ=(-56,-160)                          # 两个带座轴承 UCFL206 的高度（离梁中心）
def corner():                          # 转向头：电机平躺在梁的外侧、和梁一样高；下面是两个带座轴承，腿挂在 30 毫米轴上
    o=YS-YR
    pl=lambda z:cut(xyp([(-46,-22),(46,-22),(46,o+22),(30,o+40),(-30,o+40),(-46,o+22)],z,z+6),cyl(15.5,20,'z',0,o,z,40))
    fix=[(add(pl(CZ[0]+12),pl(CZ[1]-6),box(-46,46,-22,-16,CZ[1]-6,38)),'steel'),(add(cyl(36,20,'z',0,o,CZ[0],48),cyl(36,20,'z',0,o,CZ[1]+10,48)),'blue')]
    fix.append((add(cyl(37,190,'x',-52,o,0,48)+" | bevel(outer_rim, 14, segs=4)",cyl(37,40,'z',0,o,-20,48),box(-120,30,20,40,-20,20)),'blue'))
    leg=[(cyl(15,135,'z',0,o,CZ[0]-55,40),'steel'),(add(box(-34,34,o-34,o+34,CZ[1]-30,CZ[1]-18),cyl(26,12,'z',0,o,CZ[1]-12,48)),'steel')]
    return fix,leg
xyp=lambda P_,z0,z1:f"extrude2d([{', '.join(f'({round(a,2)}, {round(b,2)})' for a,b in P_)}], {z0}, {z1})"
def groups():
    g={k:[] for k in('body','pan','bar','rocker','bogie','steer_f','steer_r')}
    fix,leg=corner()
    for w,x,par,m in(('f',XF,'bogie',1),('r',XR,'rocker',-1)):
        T=f" | scale({m}, 1, 1) | move({x}, {YR}, {PZ})"
        for e,c in fix: g[par].append((f"({e}{T})",c))
        S='steer_'+w
        for e,c in leg: g[S].append((f"({e}{T})",c))
        zt=PZ+CZ[1]-30;g[S]+=[(prof('z',zt-130,x,YS,(zt+130)/2),'alu'),(add(box(x-38,x+38,YS+20,YS+46,R-46,R+70),box(x-38,x+38,YS-26,YS-20,R-46,R+70)),'steel'),(cyl(24,30,'y',x,YS+30,R,48),'steel')]
        g[S]+=[(at(e,x,YW,R),c) for e,c in((TY,'rubber'),(RI,'steel'),(HU,'black'))]
    # 后摇臂
    a,b=XR-55,PX-52;g['rocker']+=[(p80('x',b-a,(a+b)/2,YR,PZ),'alu'),(at(elbow(210,1),PX,YR,PZ),'steel'),(at(elbow(210,-1),PX,YR,PZ),'steel')]
    g['rocker'].append((f"({p80('x',120,112,0,0)} | rot(0, 45, 0) | move({PX}, {YR}, {PZ}))",'alu'))
    g['rocker'].append((cut(cyl(24,150,'y',PX,170,PZ,64),cyl(20,170,'y',PX,170,PZ,64)),'steel'))
    g['rocker'].append((at(xzp([(-34,16),(34,16),(17,EYE-PZ+10),(10,EYE-PZ+18),(-10,EYE-PZ+18),(-17,EYE-PZ+10)],-19,19),PX,YR,PZ),'blue'));g['rocker'].append((cyl(50,38,'y',PX,YR,PZ,64),'blue'))
    f=xzp([(-34,150),(34,150),(40,84),(100,37),(100,9),(38,-2),(26,-28),(-26,-28),(-38,-2),(-100,9),(-100,37),(-40,84)],-4,4)
    for y in(29,-29): g['rocker'].append((bg(at(f,0,y,0)),'orange'))
    g['rocker'].append((cyl(10,80,'y',BX,YR,BZ,40),'steel'))
    # 前中摇臂：斜梁
    lo,hi=-218,SR-52;g['bogie']+=[(bg(p80('x',hi-lo,(lo+hi)/2,0,-JO)),'alu'),(bg(add(cyl(30,46,'y',0,0,0,64),box(-52,52,-24,24,-24,-8))),'blue')]
    mir=lambda e:f"({e} | scale(-1, 1, 1) | move({EX}, {YR}, {PZ}))"
    g['bogie']+=[(mir(elbow(128,s)),'steel') for s in(1,-1)]
    a,b=EX+52,XF+48;g['bogie'].append((p80('x',b-a,(a+b)/2,YR,PZ),'alu'))
    MZ=R+4;g['bogie']+=[(add(f"(box(120, 26, 92, at=(6, {YS+33}, 14)) | rot(0, -45, 0) | move(0, 0, {R}))",cyl(24,30,'y',0,YS+36,R,48),f"(box(110, {YS+20-YR-20}, 60, at=(14, {(YS+20+YR+20)/2}, -2)) | rot(0, -45, 0) | move(0, 0, {R}))"),'orange')]
    g['bogie']+=[(at(e,0,YW,R),c) for e,c in((TY,'rubber'),(RI,'steel'),(HU,'black'))]
    # 车身：3030 骨架 + 面板 + 里面的东西
    B=g['body'];h=15
    for y in(1,-1):
        for z in(Z0+h,Z1-h): B.append((prof('x',X1-X0,(X0+X1)/2,y*(BW-h),z,30),'alu'))
        for x in(X0+h,PX-65,PX+65,X1-h): B.append((prof('z',Z1-Z0-60,x,y*(BW-h),(Z0+Z1)/2,30),'alu'))
        B.append((at(cut(add(box(-50,50,-6,6,-50,50),cyl(42,40,'y',0,-14,0,64)),cyl(24.5,90,'y',0,0,0,64)),PX,0,PZ)+f" | move(0, {BW-2}, 0)"+(' | scale(1, -1, 1)' if y<0 else ''),'blue'))
    for x,z in((X0+h,Z0+h),(X1-h,Z0+h),(X0+h,Z1-h),(X1-h,Z1-h),(PX,Z0+h),(DX,Z1-h)): B.append((prof('y',2*BW-60,x,0,z,30),'alu'))
    B+=[(box(95,205,-150,150,Z0+34,Z0+160),'red'),(box(-20,80,-90,90,Z0+34,Z0+90),'black'),(box(-235,-60,-140,140,Z0+34,Z0+60),'pcb')]     # 电池、电脑、驱动器
    B+=[(add(box(DX-55,DX+55,-60,60,Z1+4,Z1+12),cyl(30,44,'z',DX,0,Z1+34,64)),'blue')]
    cx=X1-40;B+=[(xzp([(cx-34,Z1+4),(cx+34,Z1+4),(cx+20,740),(cx-20,740)],-26,26),'orange')]
    for t in(35,-35): B.append((f"(box(26, 170, 56, at=(18, 0, 0)) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, 768))",'orange'));B+=[(f"(cyl(15, 8, axis=x, segs=40, at=(34, {d}, 0)) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, 768))",'black') for d in(50,-50)]
    c=3;pn=g['pan'];pn+=[(box(X0,X1,s_*BW if s_>0 else -BW-c,BW+c if s_>0 else -BW,Z0,Z1),'teal') for s_ in(1,-1)]
    pn[0]=(cut(pn[0][0],cyl(50,60,'y',PX,BW,PZ,64)),'teal');pn[1]=(cut(pn[1][0],cyl(50,60,'y',PX,-BW,PZ,64)),'teal')
    pn+=[(box(X1,X1+c,-BW-c,BW+c,Z0,Z1),'teal'),(box(X0-c,X0,-BW-c,BW+c,Z0,Z1),'teal'),(box(X0-c,X1+c,-BW-c,BW+c,Z1,Z1+4),'teal'),(box(X0,X1,-BW,BW,Z0-4,Z0),'teal')]
    g['bar']+=[(prof('y',2*LY+30,DX,0,DZ,30),'alu'),(add(box(DX-30,DX+30,-45,45,Z1+57,DZ-15),*[box(*sorted((DX+k*16,DX+k*24)),-45,45,Z1+57,DZ+18) for k in(1,-1)]),'red')]
    return g
if __name__=='__main__':
    n=0
    for k,v in groups().items(): print(k,len(v))
    m4=(-52+PX-(XR-55))+120+(SR-52+218)+(XF+48-EX-52)+2*(PZ+CZ[1]-30-130);m8=m4-2*(PZ+CZ[1]-30-130);print('4080 全车米',round(2*m8/1000,2),'4040 腿 米',round(4*(PZ+CZ[1]-30-130)/1000,2))
    m3=4*(X1-X0)+8*(Z1-Z0-60)+6*(2*BW-60)+2*LY+30;print('3030 米',m3/1000)
