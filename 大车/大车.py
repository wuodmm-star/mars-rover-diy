"""大车整车布局（第一版外形，还不是加工图）：长 1600、宽 1170、车顶 770、相机顶 945。唯一尺寸来源。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米"""
import importlib.util,os,math
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('small',os.path.join(H,'..','整车','整车.py'));q=importlib.util.module_from_spec(s);s.loader.exec_module(q)
box,cyl,add,cut,xzp=q.box,q.cyl,q.add,q.cut,q.xzp
R=203; W=165                           # 16x6.5-6 轮胎
WR=R
YW=502; XF,XR=597,-597                 # 轮子中心离车中线；前后转向轴
YR=300; YS=373.4                         # 悬挂梁、转向轴（=腿）离车中线
PX,PZ=-18,690; EX=432                  # 主转轴；前折角
P=40                                   # 悬挂的梁：4590 竖放；腿：4545；车身：3030
R2=math.sqrt(.5); SR=(EX-PX)*R2; JO=87
BX,BZ=PX+(SR-JO)*R2,PZ-(SR-JO)*R2      # 前中轮梁的关节
BW,X0,X1,Z0,Z1=200,-325,290,470,770    # 车身：半宽、前后、上下
DX,DZ,EYE,LY=-215,850,880,YR-13
def prof(ax,L,x,y,z,b=45):
    '''带槽型材：b=40 槽口 8，b=30 槽口 8；画成开槽的方条'''
    h=b/2;o=8.2;C=[]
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
YWM=YW-(YS-YR)                         # 中轮：轮轴夹板直接夹在斜梁上，所以比前后轮靠里
O=YS-YR                                # 转向轴离梁中心：板 8 + UCP206 中心高 42.9
G=28.9                                 # 主摇臂板内面离梁中心：22.5 + 4 片平垫
D=SR-JO                                # 主转轴到关节
xyp=lambda P_,z0,z1:f"extrude2d([{', '.join(f'({round(a,2)}, {round(b,2)})' for a,b in P_)}], {z0}, {z1})"
TJ=lambda X,Z:((D+X)*R2-Z*R2,(X-D)*R2+Z*R2)          # 关节坐标(X 顺着斜梁, Z 朝主转轴) -> 主转轴坐标
def plate(P_,H_,y0,y1): return cut(xzp(P_,y0,y1),*[cyl(d/2,abs(y1-y0)+40,'y',x,(y0+y1)/2,z,24) for x,z,d in H_])
B8=[(72*math.cos(math.radians(a)),72*math.sin(math.radians(a))) for a in(67.5,247.5)]      # UCFL208 两个孔
# 1 主摇臂板：后梁、主转轴轴承、关节轴承都在这一块上
ARM=[(-210,42),(-75,42),(-42,62),(4,90),(50,86),(64,45),TJ(45,D-75),TJ(45,52),TJ(104,20),TJ(104,-12),TJ(34,-28),TJ(-34,-28),TJ(-104,-12),TJ(-104,20),TJ(-45,52),TJ(-45,D-75),(-44,-90),(-62,-56),(-75,-42),(-210,-42)]
ARMH=[(x,z,9) for x in(-190,-90) for z in(22.5,-22.5)]+[(x,z,15) for x,z in B8]+[(0,0,48)]+[(*TJ(x,0),13) for x in(58.5,-58.5)]+[(*TJ(0,0),36)]+[(*TJ(x,4),9) for x in(88,-88)]
# 2 平衡杆立臂：和里侧轴承共用那两颗螺丝
LEV=[(-48,-58),(-34,-86),(-14,-84),(40,-30),(50,20),(48,82),(17,EYE-PZ-6),(8,EYE-PZ+15),(-8,EYE-PZ+15),(-17,EYE-PZ-6),(-46,30)]
LEVH=[(x,z,15) for x,z in B8]+[(0,0,48),(0,EYE-PZ,10.2)]
# 3 关节座侧板
SAD=[(-50,-JO-36),(50,-JO-36),(48,-54),(30,0),(16,26),(-16,26),(-30,0),(-48,-54)];SADH=[(x,z,9) for x in(35,-35) for z in(22.5-JO,-22.5-JO)]+[(0,0,30.2)]
# 转向头：竖着一段 4590，外侧板上装两个 UCP206；坐标原点=梁中心高、转向轴
CB,CT=-235,45; ZU,ZL=-110,-210         # 竖柱上下端；两个轴承
HCH=[(x,z,9) for x in(22.5,-22.5) for z in(-25,-165)]+[(x,z,13) for x in(60.5,-60.5) for z in(ZU,ZL)]
E0=EX-XF
FP=[(E0-136,-76),(E0-30,30),(E0-8,45),(47,45),(76,-75),(76,-233),(-76,-233),(-76,-100),(E0+62,-66),(E0+6,-64),(E0-76,-136)]
FPH=HCH+[(E0-u*R2+w*R2,-u*R2-w*R2,9) for u in(40,125) for w in(22.5,-22.5)]
RP=[(-165,45),(47,45),(76,-75),(76,-233),(-76,-233),(-76,-100),(-96,-45),(-165,-45)]
RPH=HCH+[(x,z,9) for x in(-145,-80) for z in(22.5,-22.5)]
# 转向电机：4 毫米钢板折一道弯
ZM=4;M6=[(0,25.4),(22,-12.7),(-22,-12.7)]
def seat(): return add(cut(xzp([(-40,-62),(40,-62),(40,ZM),(-40,ZM)],30.5,34.5),*[cyl(4.5,40,'y',x,32,-25,20) for x in(22.5,-22.5)]),cut(box(-40,40,30.5,O+38,ZM-4,ZM),cyl(13,20,'z',0,O,ZM,32),*[cyl(3.3,20,'z',x,O+y,ZM,20) for x,y in M6]))
def ucfl(P_,h,rr): a,c=P_;return add(f"({xyp([(-a,-14),(-c,-c),(c,-c),(a,-14),(a,14),(c,c),(-c,c),(-a,14)],0,14)})",cyl(rr,h,'z',0,0,h/2,48))
def ucp(z): return add(box(-82.5,82.5,30.5,46,z-22,z+22),cyl(41,38,'z',0,O,z,48),box(-34,34,30.5,O,z-19,z+19))       # UCP206
SKX=-42                                 # 轴座 SK30 的安装面；腿在它后面
LX=SKX-8-22.5                           # 腿中心
def sk(z): return add(box(SKX,SKX+12,-42,42,z-14,z+14),box(SKX,18,-24,24,z-14,z+14))
SKP=[(-45,-240),(45,-240),(45,-378),(-45,-378)];SKH=[(y,z,11) for y in(32,-32) for z in(-254,-334)]+[(0,z,9) for z in(-278,-310,-364)]      # 腿轴座板（y, z）
SB=-350                                # 转向轴下端；上端在联轴器里
LT=-240                                # 腿顶
KEYH=lambda y0,y1:(cyl(12.6,300,'y',0,(y0+y1)/2,0,40),box(-4.1,4.1,y0-5,y1+5,0,15.9))
AXP=[(LX-26,-28),(16,-34),(34,-18),(34,18),(16,34),(LX+28,52),(LX+28,98),(LX-26,98)];AXH=[(LX,z,9) for z in(0,38,80)]
BOF=(PZ-R-EX)*-R2
MXP=[(-40,-22),(16,-34),(34,-18),(34,18),(20,40),(4,58),(4,114),(-84,114),(-84,30)];MXH=[(BOF+w,z,9) for w in(22.5,-22.5) for z in(44,96)]
def axle(P_,H_,yc): return add(*[cut(plate(P_,H_,*yy),*KEYH(*yy)) for yy in((yc+22.5,yc+30.5),(yc-30.5,yc-22.5))],cut(cyl(22,15,'y',0,yc+4,0,40),cyl(12.6,30,'y',0,yc+4,0,40)))      # 两片夹板 + 25 的轴环
MA=((0-BX)+(R-BZ))*R2                  # 中轮轴在斜梁方向上离关节多远
LO=MA+26
PLT=[(-82,-105),(82,-105),(82,70),(-82,70)];PLH=[(x,z,7) for x in(65,-65) for z in(-90,-45,5,55)]+[(0,0,40.4)]      # 主转轴座板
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
CUTS=[('4590','后梁',PX-62-XR-45,2),('4590','斜梁',SR-10-LO,2),('4590','转向竖柱',CT-CB,4),('4545','腿',LT-(R-25-PZ),4),('3030','车身前后方向的梁',X1-X0,4),('3030','车身立柱',Z1-Z0-60,8),('3030','车身左右方向的梁',2*BW-60,7),('3030','车顶平衡杆',2*LY+30,1)]
if __name__=='__main__':
    for k,v in groups().items(): print(k,len(v))
    for c in CUTS: print(*c[:2],round(c[2]),'x',c[3])
