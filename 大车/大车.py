"""大车整车布局（第一版外形，还不是加工图）：长 1600、宽 1170、车顶 770、相机顶 945。唯一尺寸来源。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米"""
import importlib.util,os,math
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('small',os.path.join(H,'..','整车','整车.py'));q=importlib.util.module_from_spec(s);s.loader.exec_module(q)
box,cyl,add,cut,xzp=q.box,q.cyl,q.add,q.cut,q.xzp
R=203; W=165                           # 16x6.5-6 轮胎
WR=R
YW=502; XF,XR=597,-597                 # 轮子中心离车中线；前后转向轴
YR=302.6; YS=384                         # 悬挂梁、转向轴（=腿）离车中线
PX,PZ=-18,680; EX=500                  # 主转轴；前折角
P=40                                   # 悬挂的梁：4590 竖放；腿：4545；车身：3030
R2=math.sqrt(.5); SR=(EX-PX)*R2; JO=87
BX,BZ=PX+(SR-JO)*R2,PZ-(SR-JO)*R2      # 前中轮梁的关节
BW,X0,X1,Z0,Z1=195,-325,290,470,770    # 车身：半宽、前后、上下
DX,DZ,EYE,LY=-215,849,871,YR-23.5      # LY：鱼眼正好贴着立臂
def prof(ax,L,x,y,z,b=45):
    '''带槽型材：b=40 槽口 8，b=30 槽口 8；画成开槽的方条'''
    h=b/2;C=[];o=10 if b==45 else 8.2      # 45 是欧标槽 10：槽口 10、里面宽 20、深 14.5
    for u,w in((1,0),(-1,0),(0,1),(0,-1)):
        for d0,dep,wd in((-1,6,10),(6,10,20),(9.9,14.5,11)) if b==45 else((-1,b*.11,o),(b*.11,b*.27,min(o*1.75,b*.46-1))):
            c=h-(d0+dep)/2;t=dep-d0
            C.append((u*c,w*c,t if u else wd,t if w else wd))
    B=[box(-L/2,L/2,-h,h,-h,h)]+[box(-L/2-1,L/2+1,a-ta/2,a+ta/2,c-tc/2,c+tc/2) for a,c,ta,tc in C]
    r={'x':'','y':' | rot(0, 0, 90)','z':' | rot(0, 90, 0)'}[ax]
    return f"(({cut(*B)}){r} | move({x}, {y}, {z}))"
p80=lambda ax,L,x,y,z: cut(add(prof(ax,L,x,y,z+22.5),prof(ax,L,x,y,z-22.5)),box(x-L/2-2,x+L/2+2,y-20,y+20,z-12,z+12))      # 4590 竖放，中间有 24x40 的空腔
bg=lambda e:f"(({e}) | rot(0, -45, 0) | move({BX}, {YR}, {BZ}))"          # 原点=关节，X=梁往前上方
at=lambda e,x,y,z:f"(({e}) | move({x}, {y}, {z}))"
PROUD=15.5                             # 轮毂电机的轴从轮胎侧面再凸出多少才开始（样品量过再定）
def wheel():
    n=20;h=W/2;ang=(45,135,225,315);L=[f"(box(17, {W*.47}, 20, at=(0, {y}, {R-9})) | rot(0, 0, {14 if y>0 else -14}) | rot(0, {i*360/n+d}, 0))" for i in range(n) for y,d in((W*.26,0),(-W*.26,9))]
    tyre=cut(cyl(R,W,'y',0,0,0,80)+' | bevel(outer_rim, 20, segs=3)',cyl(96.2,W+20,'y',0,0,0,64),*L);stud=lambda r_,w,y,s:[f"(cyl({r_}, {w}, axis=y, segs={s}, at=(0, {y}, 34)) | rot(0, {a}, 0))" for a in ang]
    rim=cut(add(cut(cyl(96,W-18,'y',0,0,0,64),cyl(86,W+20,'y',0,0,0,64)),cyl(87,8,'y',0,h-34,0,64)),*stud(6.4,40,h-34,20))
    hub=add(cyl(72,W-44,'y',0,-16,0,64),cyl(24,PROUD+7,'y',0,-h+3.5-PROUD/2,0,48),cyl(12.5,60,'y',0,-h-PROUD-30,0,40),*stud(6,24,h-27,20))
    lug=cut(add(*stud(10,10,h-24.9,6)),*stud(6.3,40,h-25,20))
    return tyre,rim,hub,lug
TY,RI,HU,LUG=wheel()
# ---------------- 全部拧螺丝：平板 + 折弯板 + 标准件，不焊、不车 ----------------
YWM=YR+30.5+W/2+PROUD                  # 中轮：轮轴夹板直接夹在斜梁上，所以比前后轮靠里
O=YS-YR                                # 转向轴离梁中心：半根梁 22.5 + 转向板 16 + UCPA206 中心高 42.9
G=30.5                                 # 主摇臂板内面离梁中心：22.5 + 8 毫米整块铝垫板（和其余铝板同厚，取代 4 片平垫）
D=SR-JO                                # 主转轴到关节
xyp=lambda P_,z0,z1:f"extrude2d([{', '.join(f'({round(a,2)}, {round(b,2)})' for a,b in P_)}], {z0}, {z1})"
TJ=lambda X,Z:((D+X)*R2-Z*R2,(X-D)*R2+Z*R2)          # 关节坐标(X 顺着斜梁, Z 朝主转轴) -> 主转轴坐标
def plate(P_,H_,y0,y1): return cut(xzp(P_,y0,y1),*[cyl(d/2,abs(y1-y0)+40,'y',x,(y0+y1)/2,z,24) for x,z,d in H_])
B8=[(72*math.cos(math.radians(a)),72*math.sin(math.radians(a))) for a in(67.5,247.5)]      # UCFL208 两个孔
# 1 主摇臂板：后梁、主转轴轴承、关节轴承都在这一块上
ARM=[(-210,42),(-75,42),(-42,62),(4,90),(50,86),(64,45),TJ(45,D-75),TJ(45,52),TJ(80,18),TJ(80,-14),TJ(34,-28),TJ(-34,-28),TJ(-80,-14),TJ(-80,18),TJ(-45,52),TJ(-45,D-75),(-44,-90),(-62,-56),(-75,-42),(-210,-42)]
ARMH=[(-190,22.5,11),(-90,-22.5,11)]+[(x,z,15) for x,z in B8]+[(0,0,48)]+[(*TJ(x,0),15) for x in(58.5,-58.5)]+[(*TJ(0,0),36)]
# 2 平衡杆立臂：和里侧轴承共用那两颗螺丝
LEV=[(-48,-58),(-34,-86),(-14,-84),(40,-30),(50,20),(48,82),(17,EYE-PZ-6),(8,EYE-PZ+15),(-8,EYE-PZ+15),(-17,EYE-PZ-6),(-46,30)]
# 里侧主摇臂板和立臂做成一块：不用再叠一块板
ARMI=[(-75.0,42.0),(-42.0,62.0),(-39.0,64.0),(-17.0,EYE-PZ-6),(-8.0,EYE-PZ+15),(8.0,EYE-PZ+15),(17.0,EYE-PZ-6),(46.7,86.3),(50.0,86.0),(64.0,45.0),(84.8,-21.2),(192.5,-128.9),(241.3,-128.2),(263.9,-150.8),(241.3,-193.2),(193.2,-241.3),(150.8,-263.9),(128.2,-241.3),(128.9,-192.5),(21.2,-84.8),(-44.0,-90.0),(-62.0,-56.0),(-75.0,-42.0),(-210.0,-42.0),(-210.0,42.0)]      # = ARM 和 LEV 拼在一起的外轮廓；这两个改了要重算
ARMIH=ARMH+[(0,EYE-PZ,10.2)]+[(*TJ(x,z),4.2) for x,z in((3,77),(25,99),(-33,89),(-19,75))]      # 四个扎带孔
# 2b 主摇臂垫板：整块 6mm 铝板夹在主摇臂板和后梁之间，取代 4 片平垫叠罗汉
ARMP=[(-210,42),(-75,42),(-75,-42),(-210,-42)];ARMPH=[(-190,22.5,11),(-90,-22.5,11)]
# 3 关节座侧板
SAD=[(-50,-JO-36),(50,-JO-36),(48,-54),(30,0),(18,34),(-18,34),(-30,0),(-48,-54)];SADH=[(35,22.5-JO,11),(-35,-22.5-JO,11)]+[(0,0,30.2)]
# 转向头：一块 16 厚的平板贴在梁外侧，两个轴承拧在板上，电机坐在板顶上。坐标原点=梁中心高、转向轴
ZU,ZL=-76,-196                         # 两个轴承（跨距 120）
HT=16;UY=22.5+HT;UZ1=45                # 转向板厚、板外面、板顶（和梁顶平齐）
ZM=UZ1+16;MY=O-35;M6=[(0,-25.4),(22,12.7),(-22,12.7)]       # 电机座上表面；电机身子的中心线（在梁的上方）；三颗 M6（相对转向轴）
HEAD=[(-54,-223),(54,-223),(74,-70),(74,UZ1),(-122,UZ1),(-134,33),(-134,-14),(-108,-42),(-74,-70)]
B14=[(x,z) for z in(ZU,ZL) for x in(33,-33)]
FBH=[(-46,22.5),(-112,22.5),(-87.5,-22.5)];RBH=[(34,22.5)]+FBH      # 前梁三颗 M10，后梁四颗：从梁里侧穿进来，直接拧进转向板
STW=[(-79,8),(50,0)]                    # 电机座的两颗 M5，从外面拧进转向板
HEADH=[(x,z,15) for x,z in B14]+[(x,z,10.3) for x,z in RBH]+[(x,z,5.2) for x,z in STW]+[(11,-145,5.2)]
CPH=[(48,O-4),(-151.5,MY)]              # 电机盖子的两颗 M5，拧进电机座里的热熔铜螺母
SEAT=[(-147,0),(63,0),(63,O+14),(38,O+42),(-38,O+42),(-62,O+2),(-147,O+2),(-160,MY+14),(-160,MY-14)]
yz=lambda P_,x0,x1:f"({xzp(P_,-x1,-x0)} | rot(0, 0, 90))"      # P_=(y,z) 的轮廓，沿 x 拉出厚度
def seat():     # 打印的电机座：托住电机的底板 + 贴着转向板的立边 + 两条筋，一个整件；立边中间往下伸一小块，背面的槽放角度传感器
    return cut(add(xyp(SEAT,UZ1,ZM),box(-92,60,UY,UY+9,-10,UZ1+1),box(-15,15,UY,UY+9,-34,-9),*[yz([(UY+8,-10),(UY+8,UZ1+1),(O+30,UZ1+1),(O+30,38)],*q) for q in((33,39),(-39,-33))]),
        box(-10.5,10.5,UY-1,UY+5,-35,-7),box(-3,3,UY-1,UY+5,-8,ZM+1),box(-19,3,UY-1,UY+5,ZM-10,ZM+1),*[f"({cyl(7.5,46,'z',0,0,0,28)} | rot(-34.5, 0, 0) | move({x}, 16.5, 53))" for x in(-122,)],box(-161,-113,-1,14,44,54),box(-125,-45,MY-20,MY+20,ZM-1,ZM+10),cyl(31.1,200,'x',-88,MY,ZM+35,48),cyl(13,60,'z',0,O,ZM,32),*[cyl(3.4,60,'z',x,O+y,ZM,20) for x,y in M6],*[cyl(7,20,'z',x,O+y,UZ1-2,24) for x,y in M6],
        *[cyl(3.2,22,'z',x,y,ZM,20) for x,y in CPH],*[cyl(2.75,60,'y',x,UY,z,16) for x,z in STW],*[cyl(6,30,'y',x,UY+24,z,20) for x,z in STW])
def ucfl(P_,h,rr): a,c=P_;return add(f"({xyp([(-a,-14),(-c,-c),(c,-c),(a,-14),(a,14),(c,c),(-c,c),(-a,14)],0,14)})",cyl(rr,h,'z',0,0,h/2,48))
def ucp(z): return add(box(-47,47,UY,UY+20,z-25,z+25),cyl(41,38,'z',0,O,z,48),box(-34,34,UY,O,z-19,z+19))       # UCPA206：底座长 94、孔距 66、螺纹 M14 深 18、中心高 42.9、总高 84
SB,ST=-360,0                           # 转向轴下端、上端（在联轴器里）
TW,TT=40,5                             # 腿：40x40x5 冷拔方管，里面正好插进 30 的轴
LT=-218.5;LB=R-PZ-32                   # 方管上口（顶住下轴承的内圈）、下口。上口四个角切掉 5 高，不然转起来碰轴承底座
PZT=-237;NOTCH=8.8                     # 两颗 M8 顶丝的高度；上口每边留下的一小截的半宽
MAGZ,MAGA=-20,38                       # 三颗磁铁粘在联轴器下半截：高度、相邻隔多少度
PINZ=-342                              # 一颗 M10 沿前后方向穿过方管和轴
KEYH=lambda y0,y1:(cyl(12.6,300,'y',0,(y0+y1)/2,0,40),box(-4.1,4.1,y0-5,y1+5,0,15.9))
KEYH2=lambda z:(cyl(12.6,60,'y',0,0,z,40),box(-4.1,4.1,-30,30,z,z+15.9))
BOF=(PZ-R-EX)*-R2
MXP=[(-34,-18),(-16,-34),(16,-34),(34,-18),(BOF+44,30),(BOF+44,114),(BOF-44,114),(BOF-44,30)];MXH=[(BOF+22.5,44,11),(BOF-22.5,98,11)]
def axle(P_,H_,yc): return add(*[cut(plate(P_,H_,*yy),*KEYH(*yy)) for yy in((yc+22.5,yc+30.5),(yc-30.5,yc-22.5))],cut(cyl(22,15,'y',0,yc+15,0,40),cyl(12.6,30,'y',0,yc+15,0,40)))      # 两片夹板 + 25 的轴环
MA=((0-BX)+(R-BZ))*R2                  # 中轮轴在斜梁方向上离关节多远
LO=MA+26
XEB=((EX-BX)+(PZ-BZ))*R2               # 斜梁中心线走到主转轴高度时离关节多远
SKB=72                                 # 主转轴两边的立柱离主转轴多远，中间放得下 SK40（宽 114）
import importlib.util,sys
class ME: pass
def parts():
    for k,v in list(globals().items()):
        if not k.startswith('__'): setattr(ME,k,v)
    s=importlib.util.spec_from_file_location('lj',os.path.join(H,'零件.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m.build(ME),m.STEPS
def groups():
    g={k:[] for k in('body','pan','bar','rocker','bogie','steer_f','steer_r')}
    for _,k,e,c,q,s,_m in parts()[0]:
        if q=='rod': continue
        g[q].append((e,c))
        if s and q in('body','pan','bar'): g[q].append((f"({e} | scale(1, -1, 1))",c))
    return g
# 电器底板：3 厚铝板铺在车身下面的横梁上，电池、电脑、驱动器都固定在它上面。4.5 的小孔阵用来穿扎带或上小螺丝
EPX0,EPX1,EPY=-306,202,163;EPL=[(EPX0,-EPY),(EPX1,-EPY),(EPX1,EPY),(EPX0,EPY)]
STX=(115,185);EPF=[(x,s*151,9) for x in STX for s in(1,-1)]+[(PX,s*110,9) for s in(1,-1)];EPH=EPF+[(x,y,4.5) for x in(*range(-280,-50,40),20,60) for y in range(-120,121,40)]
CUTS=[('4590','后梁',PX-62-XR+85,2),('4590','斜梁（上头锯 45 度）',XEB+108.6-LO,2),('方管 40x40x5','腿',LT-LB,4),('3030','车身前后方向的梁',X1-X0,4),('3030','车身立柱',Z1-Z0-60,8),('3030','车身左右方向的梁（含电池下面两根、装平衡杆轴承两根）',2*BW-60,9),('3030','车顶平衡杆',2*LY+30,1)]
if __name__=='__main__':
    for k,v in groups().items(): print(k,len(v))
    for c in CUTS: print(*c[:2],round(c[2]),'x',c[3])
