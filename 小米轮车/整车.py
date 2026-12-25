"""火星车整车模型：唯一的尺寸来源。生成 sculta 模型、切割清单、板子图。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。
**小米轮版：这里的数乘 1.5 才是真毫米**（出拆解.py 出图时乘）。标准件都按真尺寸除以 1.5 写。"""
import re,os,math
HERE=os.path.dirname(os.path.abspath(__file__))
S=1.5                                  # 放大倍数
AR_=20/2/S; BO=32/2/S; BWD=7/S           # 转轴 20 毫米；6804 轴承 20×32×7
WR=85; YW=190; YR=139                  # 轮半径 / 轮中心 / 悬挂型材 离车中线
YA=YR+65                               # 转向头那几件的图是按型材中心在 y=-65 画的
H4=40/2/S; M8=8/2/S                     # 悬挂型材 4040 的半宽、M8 半径。型材要买端头中心孔 6.8 毫米的，攻完牙就是图上的 M8
# 转向轴往车里歪 8.4 度：落地点离轮子中间只有 2 厘米，轮子磕石头时不容易把舵机掰动（模拟定的）
TLT=8.4; YG=265/S; ZP=(YG-YR)/math.tan(math.radians(TLT))-WR     # 落地点 y、转向轴穿过型材中线的高度（从轮轴算）
BY=YR-YW                                # 型材中线在车轮坐标里的 y
tls=lambda y=-65: f" | move(0, {-y}, {-ZP}) | rot({TLT}, 0, 0) | move(0, {y}, {ZP})"
tl=lambda e,y=-65: f"({e}{tls(y)})"
def spin(a,y): return f" | move(0, {-y}, {-ZP}) | rot({-TLT}, 0, 0) | rot(0, 0, {a}) | rot({TLT}, 0, 0) | move(0, {y}, {ZP})" if a else ''
XF,XR=260,-300                         # 前、后转向轴
# 悬挂外形照 JPL 原版：后梁水平通到主转轴，折 45 度往下，斜梁和它垂直，四条腿一样长
PX,PZ=-10,313                          # 主转轴 = 后梁和下折臂的交点
LIFT=124; ZT=WR+104+LIFT               # 四个固定座里的管子中心高 = PZ
EX=176                                 # 前折角的交点 x（z 也是 PZ）
R2=math.sqrt(.5)
SR=(EX-PX)*R2                          # 主转轴到斜梁中心线的垂距 131.5
JO=34; SB=SR-JO                        # 关节轴比斜梁中心高 51 毫米
BX,BZ=PX+SB*R2,PZ-SB*R2                # 前中轮斜梁的关节
MN=(EX-(PZ-WR))*-R2                    # 中轮轴到斜梁中心线的垂距 36.8
MA=-(BX*R2+(BZ-WR)*R2)                 # 中轮轴在斜梁方向上离关节多远
BL,BW=330,224; BC=-10                  # 车身长宽、中心 x
Z0,Z1=205,360                          # 车身底、顶
DX=-110; DZ=414; EYE=428.5             # 平衡杆：中心高 / 球头高
def box(x0,x1,y0,y1,z0,z1): return f"box({x1-x0}, {y1-y0}, {z1-z0}, at=({(x0+x1)/2}, {(y0+y1)/2}, {(z0+z1)/2}))"
def cyl(r,h,axis,x,y,z,segs=64): return f"cyl({r}, {h}, axis={axis}, segs={segs}, at=({x}, {y}, {z}))"
def add(*a): return a[0]+''.join(f" | add({b})" for b in a[1:])
def cut(a,*b): return a+''.join(f" | cut({c})" for c in b)
xzp=lambda P,y0,y1:f"extrude2d([{', '.join(f'({round(a,2)}, {round(b,2)})' for a,b in P)}], {-y1}, {-y0}) | rot(90, 0, 0)"      # (x,z) 轮廓沿 y 拉伸
CUTS=[]                                # 型材: (名称, 长, 每车数量)
def rail(name,axis,L,cx,cy,cz,n=None):
    if n and (name,L,n) not in CUTS: CUTS.append((name,L,n))
    d={'x':(L,20,20),'y':(20,L,20),'z':(20,20,L)}[axis]
    return f"box({d[0]}, {d[1]}, {d[2]}, at=({cx}, {cy}, {cz}))"

# ---- 铝方管：全车一种 20x20x1.5：横穿孔(沿 Y)和竖穿孔(沿 Z)都按离管子中点的距离写 ----
TW=2/S; BW_=TW; TUBES=[]                       # (名称, 长, 每车数量, 横穿孔, 竖穿孔)
def tube(name,axis,L,cx,cy,cz,n,hy,hz=(),hx=()):
    if n and not any(t[0]==name for t in TUBES): TUBES.append((name,L,n,tuple(hy)+tuple(hx),tuple(hz)))
    i=20-2*TW;d={'x':(L,20,20),'z':(20,20,L)}[axis];q={'x':(L+2,i,i),'z':(i,i,L+2)}[axis]
    p=lambda o:(cx+o,cz) if axis=='x' else (cx,cz+o)
    return cut(f"box({d[0]}, {d[1]}, {d[2]}, at=({cx}, {cy}, {cz}))",f"box({q[0]}, {q[1]}, {q[2]}, at=({cx}, {cy}, {cz}))",
      *[cyl(2.2,30,'y',p(o)[0],cy,p(o)[1],24) for o in hy],*[cyl(2.2,30,'z',cx+o,cy,cz,24) for o in hz],*[cyl(2.2,30,'x',cx,cy,cz+o,24) for o in hx])
def strip(x0,x1,a=None,b=None):          # 4040 槽口里压的胶条：顶上一条 x0..x1，两边各一条 a..b。挡水，不让水顺着槽流到舵机
    q=[box(x0,x1,-4/S,4/S,15/S,19.9/S)]+([box(a,b,*sorted((s*15/S,s*19.9/S)),-4/S,4/S) for s in(1,-1)] if a is not None else [])
    return f"({add(*q)} | move(0, {YR}, {PZ}))"
P4=[]                                  # 悬挂型材: (名称, 长, 每车数量)
def p40(name,x0,x1,z=0,n=2):
    '''悬挂用的 4040 带槽型材（槽 8，轻型），沿 X 放。不打横孔，只在端头中间的孔攻 M8 牙'''
    if not any(q[0]==name for q in P4): P4.append((name,x1-x0,n))
    k=1/S;c=(x0+x1)/2;L=x1-x0+2;C=[box(c-L/2,c+L/2,a*15*k-3.5*k,a*15*k+3.5*k,b*15*k-3.5*k,b*15*k+3.5*k) for a in(1,-1) for b in(1,-1)]
    for r0,r1,w in((17,21,4.1),(11,17,10),(7.5,11,6)):
        for s in(1,-1): a,b=sorted((s*r0*k,s*r1*k));C+=[box(c-L/2,c+L/2,a,b,-w*k,w*k),box(c-L/2,c+L/2,-w*k,w*k,a,b)]
    return f"({cut(box(x0,x1,-H4,H4,-H4,H4),*C,cyl(M8+.05,L,'x',c,0,0,24))} | move(0, 0, {z}))"
BT=[]                                  # 车身管: (名称, 长, 每车数量, [(孔方向, 离中点, 大孔在哪面)])
def btube(name,axis,L,cx,cy,cz,n=None,H=()):
    '''车身用的 2020 欧标带槽型材（槽口 6.3、壁 1.5）。不打孔，H 不再用'''
    if n and not any(q[0]==name for q in BT): BT.append((name,L,n))
    C=[]
    for u,w in((1,0),(-1,0),(0,1),(0,-1)):
        for c,a,b in((9.2,1.8,5.5),(6,4.5,11)): C.append((u*c,w*c,a if u else b,a if w else b))
    e=cut(box(-L/2,L/2,-10,10,-10,10),*[box(-L/2-1,L/2+1,a-ta/2,a+ta/2,c-tc/2,c+tc/2) for a,c,ta,tc in C])
    return f"(({e}){dict(x='',y=' | rot(0, 0, 90)',z=' | rot(0, 90, 0)')[axis]} | move({cx}, {cy}, {cz}))"
def corner_br(pl,x,y,z,a,b):            # 20 系列角码 20×20×17：pl 所在平面，(x,y,z) 内角点，a、b 两条边朝哪
    e=f"extrude2d([(0, 0), ({20*a}, 0), ({20*a}, {4*b}), ({4*a}, {20*b}), (0, {20*b})], -8.5, 8.5)" if a*b>0 else f"extrude2d([(0, {20*b}), ({4*a}, {20*b}), ({20*a}, {4*b}), ({20*a}, 0), (0, 0)], -8.5, 8.5)"
    return f"(({e}){dict(xy='',xz=' | rot(90, 0, 0)',yz=' | rot(90, 0, 0) | rot(0, 0, 90)')[pl]} | move({x}, {y}, {z}))"
LN={35:60/S,45:60/S,10:16/S,12:20/S}; L35=35/S      # 夹板的长螺丝全用 60 长，夹轴的用 35 长：穿过防松螺母还能多出两牙
GAP=.25/S                              # 方套和 4040 每边留 0.25 毫米（先打一小段试）
def bolt(axis,x,y,z,h,n,ln,rs=2,nut=5,rn=4,hh=4,rh=3.5):           # 真的是 M6，长度换成买得到的
    ln=LN.get(ln,ln)                    # M4：h=头下平面 n=螺母贴合面 ln=螺丝长；x/y/z 里沿轴那个不用
    s=1 if h>n else -1;c=lambda r,a,b:cyl(r,abs(a-b),axis,*{'x':((a+b)/2,y,z),'y':(x,(a+b)/2,z),'z':(x,y,(a+b)/2)}[axis],24)
    return add(c(rs,h,h-s*ln),c(rh,h,h+s*hh),*([c(rn,n,n-s*nut)] if nut else []))
m8=lambda axis,x,y,z,h,s,L=16: bolt(axis,x,y,z,h,h-s,L/S,rs=M8,nut=0,hh=4.4/S,rh=14/2/S)       # M8 圆头螺丝：h=头下平面，s=头朝哪边
H8=8.4/2/S                              # M8 过孔
def rivnut(x,y,z): return cut(add(cyl(4.5,.8,'z',x,y,z+.4,24),cyl(2.95,11,'z',x,y,z-5,24)),cyl(2,30,'z',x,y,z,24))
RP=lambda x,y,z:cyl(5,2,'z',x,y,z,32)       # 打印件底面给拉铆螺母帽让位
HA=(23,-23)                            # 每个夹紧处统一：横穿 ±23，竖穿 0
EX0,EX1=XF+43,XR-43                      # 前、后端头：型材顶到转向座的端墙
AT=(31,91); AD=(33,72); AF=(16,46); AB=(20,62)       # 折角板上的 M8：后梁 / 下折臂 / 前短梁 / 斜梁，离折角交点
bg=lambda e:f"{e} | rot(0, -45, 0) | move({BX}, {YR}, {BZ})"      # 斜梁坐标：原点=关节，X=斜梁往前上方
el=lambda e:f"{e} | move({PX}, {YR}, {PZ})"                       # 主转轴折角坐标
ef=lambda e:f"{e} | scale(-1, 1, 1) | move({EX}, {YR}, {PZ})"      # 前折角 = 主折角左右翻过来
arm=lambda e:f"{e} | rot(0, 45, 0)"                               # 沿下折臂的坐标（X=离交点距离）
STR=8; STX,STZ=48,13.1                  # 限位套：半径、离关节的位置。斜梁转到约 30 度时顶住（模拟：20 度只能过 15 厘米坎，30 度能过 20 厘米）
BX0=-169; BZB=238                      # 官方电机板：左后角 x、板底高
brd=lambda X,Y:(BX0+X,11-Y)            # 官方板坐标 -> 车身坐标
POST=[brd(*q) for q in((216,4),(216,96),(125,-74),(90,-74))]; POSTB=[brd(*q) for q in((4,4),(4,96))]
# ---------------- 打印件 ----------------
PR={}
PT=4/S
# 关节轴承座：下面一个方套从斜梁的下头套进来，上面的圆筒装两个 6804，夹在两片大折角板中间
BBX=(20,-20); BBL=45/S                   # 下面两颗螺丝的位置、方套半长
RD=15.4; RIM=H4-.3/S                      # 两边的圆面垫高，离铝板只留 0.3 毫米：横着磕时先顶到铝板上，塑料受力少一半（算过；光把方套加长没用）
def bblock():   # 原点=关节，X=斜梁方向；y 离悬挂中心
    zt=H4-JO
    s=add(cyl(17,25.2,'y',0,0,0,96),xzp([(-BBL+2,zt+2),(-24,-12.5),(-18.5,-5),(-17,0),(17,0),(18.5,-5),(24,-12.5),(BBL-2,zt+2)],-12.6,12.6),xzp([(-BBL,zt+3),(-24,zt+4.4),(24,zt+4.4),(BBL,zt+3),(BBL,-JO-H4-4),(-BBL,-JO-H4-4)],-17.5,17.5))
    s=add(s,*['('+cut(cyl(RD,RIM-12.5,'y',0,k*(RIM+12.5)/2,0,96),cyl(11.6,60,'y',0,0,0,96))+')' for k in(1,-1)])
    return cut(s,box(-BBL-1,BBL+1,-H4-GAP,H4+GAP,-JO-H4-GAP,zt+GAP),*[cyl(BO+.05,BWD+.1,'y',0,k*(12.65-BWD/2),0,96) for k in(1,-1)],cyl(8.9,40,'y',0,0,0,96),*[cyl(H8,9,'z',d,0,-JO-H4-4,24) for d in BBX])
PR['bblock']=bblock()
# 折角铝板 4 毫米。外形用 shapely 拼：几个圆和长条并起来，里角倒圆
from shapely.geometry import Point,LineString
from shapely.ops import unary_union
def outline(*g,f=9):
    q=unary_union(g).buffer(f,quad_segs=8).buffer(-f,quad_segs=8).simplify(.06);assert q.geom_type=='Polygon' and not len(q.interiors);P=[(round(x,2),round(z,2)) for x,z in q.exterior.coords[:-1]]
    return P if q.exterior.is_ccw is False else P[::-1]
dn=lambda s,w=0:(s*R2+w*R2,-s*R2+w*R2)     # 沿下折臂走 s、往前上方偏 w
disc=lambda p,r:Point(*p).buffer(r,quad_segs=12)
bar_=lambda a,b,h=H4:LineString([a,b]).buffer(h,cap_style='flat')
EH=((-10,-26),(15,21))                 # 夹住主转轴的那一块的两颗长螺丝
JH=[dn(SB-STZ,k*STX) for k in(1,-1)]     # 两个限位套
RPO=outline(bar_((-AT[1]-8,0),(0,0)),disc((0,0),33),bar_((0,0),dn(SB-10)),*[disc(dn(SB),12.5).union(disc(q,6)).convex_hull for q in JH],disc(dn(SB),RD),*[disc(dn(SB-30),12).union(disc(q,6)).convex_hull for q in JH])
EPO=outline(bar_((-AF[1]-6.4,0),(0,0)),bar_((0,0),dn(AB[1]+7)),disc((0,0),27))
def plate(P,s,h8,h6=(),big=()):
    return cut(f"extrude2d([{', '.join(f'({x}, {z})' for x,z in P)}], {min(-s*H4,-s*(H4+PT))}, {max(-s*H4,-s*(H4+PT))}) | rot(90, 0, 0)",*[cyl(H8,60,'y',x,0,z,24) for x,z in h8],*[cyl(2.2,60,'y',x,0,z,24) for x,z in h6],*[cyl(r,60,'y',x,0,z,96) for x,z,r in big])
RP8=[(-a,0) for a in AT]+[dn(a) for a in AD]; EP8=[(-a,0) for a in AF]+[dn(a) for a in AB]
rplate=lambda s: plate(RPO,s,RP8,[*EH,*JH],[(0,0,15.1),(*dn(SB),AR_+.05)])      # 主轴处的大折角板：一直伸到关节，关节轴就穿在两片板上
eplate=lambda s: plate(EPO,s,EP8)
# 主转轴夹座：夹在两片大折角板中间，抱住 45 管，上面伸出平衡杆拉臂
def pclamp():
    q=add(cyl(21.5,2*H4-.2,'y',0,0,0,96),cyl(8,2*H4-.2,'y',EH[0][0],0,EH[0][1],48),cyl(7.5,2*H4-.2,'y',EH[1][0],0,EH[1][1],48),xzp([(-16.5,8),(16.5,8),(9,EYE-PZ+4),(5,EYE-PZ+9),(-5,EYE-PZ+9),(-9,EYE-PZ+4)],-H4+.1,H4-.1))
    return cut(q,cyl(15.1,60,'y',0,0,0,96),box(-1,1,-16,16,10,44),cyl(2.2,60,'x',0,0,35,24),*[cyl(2.2,60,'y',x,0,z,24) for x,z in EH],cyl(2.2,60,'y',0,0,EYE-PZ,24),*[xzp([(-11,48),(11,48),(5,EYE-PZ-10),(-5,EYE-PZ-10)],*sorted((s*5,s*16))) for s in(1,-1)])
PR['pclamp']=pclamp()
PR['stopb']=cut(cyl(STR,2*H4-.2,'y',0,0,0,64),cyl(2.2,40,'y',0,0,0,24))        # 限位套，也把两片板撑住
# 车身轴承座：夹在两根立柱之间，两个 6809。上面两颗螺丝拧在顶上的长梁，下面一前一后拧在立柱上，上下拉开，横着磕也拉不脱
TSL=YR-H4-PT-112.2                     # 隔套长
BB=((30,37),(-30,37),(41,-14),(-41,-53.5))      # 四颗螺丝（离主转轴）
def bearing():
    X=lambda a,b:(PX+a,PX+b);xz=lambda P,a,b:f"({xzp([(PX+x,PZ+z) for x,z in P],a,b)})"
    s=add(xz([(-30.8,27),(30.8,27),(30.8,-20),(12,-34),(-8,-60),(-30.8,-60)],87.8,112),xz([(-44,45),(44,45),(44,27),(50,24),(50,-22),(30,-22),(30,0),(-30,0),(-30,-61),(-50,-61),(-50,24),(-44,27)],82,91.9),cyl(25.5,12,'y',PX,68,PZ,96),cyl(22,50,'y',PX,87,PZ,96),box(*X(-25,25),62,112,PZ-2.5,PZ+2.5),box(*X(-2.5,2.5),62,112,PZ-25,PZ+25))
    return cut(s,*[cyl(58/2/S+.05,BWD+.15,'y',PX,y,PZ,96) for y in(112-BWD/2,62+BWD/2)],cyl(15.8,60,'y',PX,87,PZ,96),*[cyl(17.7,1,'y',PX,y,PZ,96) for y in(107,67)],
      *[q for a,b in BB for q in(cyl(2.2,20,'y',PX+a,90,PZ+b,24),cyl(4.4,10,'y',PX+a,82.2,PZ+b,32))])
PR['bearing']=bearing()
# 平衡杆转座：底座坐在两根顶横梁上，两个 6901；上件夹住杆
STOPX=23.9                             # 挡墙内面：平衡杆转到约 18 度（摆臂约 20 度）顶住
def dbase():
    s=add(box(DX-33,DX+33,-41,41,360.2,366),cyl(17,19.6,'z',DX,0,360.2+9.8,96),*[box(*sorted((DX+a*STOPX,DX+a*32)),-19,19,360.2,393) for a in(1,-1)])
    return cut(s,cyl(BO+.05,BWD+.1,'z',DX,0,379.85-BWD/2,96),cyl(BO+.05,BWD+.1,'z',DX,0,360.15+BWD/2,96),cyl(8.9,40,'z',DX,0,370,96),*[cyl(2.2,40,'z',DX+a*25,b*33,363,24) for a in(1,-1) for b in(1,-1)],*[RP(DX+a*25,b*33,360) for a in(1,-1) for b in(1,-1)],*[cyl(4,4,'z',DX+a*25,b*33,366.4,24) for a in(1,-1) for b in(1,-1)])
PR['dbase']=dbase()
PR['dtop']=cut(add(box(DX-18,DX+18,-22,22,380.6,404),box(DX-18,DX+18,-40,40,396,404),box(DX-18,DX-10.2,-40,40,396,420),box(DX+10.2,DX+18,-40,40,396,420)),cyl(AR_+.1,19.6,'z',DX,0,389.5,96),
  box(DX+4,DX+30,-1,1,380,395.5),cyl(2.2,60,'y',DX+12.5,0,388,24),*[cyl(4.2,10,'y',DX+12.5,k*20,388,24) for k in(1,-1)],*[cyl(2.2,60,'x',DX,b*32,DZ,24) for b in(1,-1)])
# 相机架：左右各偏 35 度，装在车顶前横梁
CAMX=BC+BL/2-10; CAMZ=400                # 相机中心高：要从前舵机（顶 397）上面看过去
def cam():
    s=add(box(CAMX-10,CAMX+10,-45,45,360.2,366),box(CAMX-9,CAMX+9,-25,25,360.2,CAMZ-2))
    p=lambda t:f"box(5, 100, 30, at=(26, 0, 0)) | rot(0, 0, {t}) | move({CAMX-14}, {(1 if t>0 else -1)*46}, {CAMZ})"
    return s,p
s,p=cam()
PR['cam']=cut(add(s,box(CAMX-6,CAMX+6,-60,60,CAMZ-14,CAMZ-2),f"({p(35)})",f"({p(-35)})"),*[cyl(2.2,30,'z',CAMX,b,363,24) for b in(36,-36)],*[RP(CAMX,b,360) for b in(36,-36)],*[cyl(4,4,'z',CAMX,b,366.4,24) for b in(36,-36)],box(CAMX-6,CAMX+6,-21.5,21.5,350,CAMZ-18))

# 电池座：放在底板上，两条绑带从两侧长孔穿过；内 56×162，电池小就垫泡棉
BTX=94
# 多孔板：2 毫米铝板，满板 4.5 的孔，孔距 11.4（正好对上两根横梁的槽）。架在两根横梁上，电脑用扎带捆在上面
GP=11.4;MPX=(21,155);MPY=87
MPH=[(31+GP*i,GP*k) for i in range(11) for k in range(-7,8)]
def multi(): return cut(box(*MPX,-MPY,MPY,288.05,290),*[f"cyl(2.25, 6, segs=10, at=({round(x,2)}, {round(y,2)}, 289))" for x,y in MPH])
# 电路板支柱：长的站底板，短的站后横梁，M3 自攻
PR['post_long']=cut(cyl(4,32.6,'z',0,0,205.2+16.3,48),cyl(1.25,60,'z',0,0,220,24))
PR['post_short']=cut(cyl(4,12.6,'z',0,0,225.2+6.3,48),cyl(2.2,8,'z',0,0,227,24),cyl(1.25,20,'z',0,0,235,24))
MC=43                                  # 中轮座中心离轮轴（沿斜梁）
yzp=lambda P,w:f"extrude2d([{', '.join(f'({a}, {b})' for a,b in P)}], {-w}, {w}) | rot(90, 0, 0) | rot(0, 0, 90)"
# ======== 轮毂电机：小米款 10 寸 70/65-6.5，电机和轮胎是一体的，只有一边有轴 ========
# 买到先量这几个数：轮子直径、宽，轴从壳子伸出多长、多粗、两个平面之间多宽
HR,HW2,AXL,AXR,AXF=255/2/S,70/2/S,70/S,16/2/S,13.5/S     # 真毫米：直径 255、宽 70、轴长 70（卖家图）；轴粗 16、平面间距 13.5 是猜的
RB=14; FR=-28; END=-81                 # 夹轴的圆筒半径、筒的前端（离电机壳 6）、后盖末端
AY=BY                                   # 转向轴穿过型材中线处，离轮子中心
LB=-64                                  # 腿的背面（后盖从这里盖上去）
HL,HU,YF,YU=11,14.2,-29,AY+19.5           # 腿下半截、上半截的半宽；下半截、上半截的外面
AE=-HW2-AXL                             # 轴的末端，电线从这里出来
CLY=(-37,-49); CLZ=-13.6                # 两颗夹紧螺丝
def bcut():       # 轴孔两边是平的，电机使劲时轴不会转；下面锯开一条缝，两颗螺丝一拧就夹紧
    f=AXF/2+.1
    return [cut(cyl(AXR+.1,70,'y',0,-60,0,64),box(f,12,-99,-20,-12,12),box(-12,-f,-99,-20,-12,12)),box(-1,1,LB-3,FR+3,-30,0),
      *[q for y in CLY for q in(cyl(2.2,60,'x',0,y,CLZ,24),cyl(4.2,12,'x',14.4,y,CLZ,24),f"(cyl(4.3, 12, axis=x, segs=6, at=(-14, {y}, {CLZ})))")]]
def knob(y0): return add(cyl(RB,FR-y0,'y',0,(FR+y0)/2,0,96),box(-12,12,y0,FR,-19,-2))        # 夹轴的头
LTP=115.6                                 # 腿顶（顶着下轴承，沿转向轴量）
FRONT=[(-HL,-19),(HL,-19),(HL,86),(-HL,86)]           # 后盖正面的轮廓
def wleg():       # 一根直杆：下头夹电机轴，上头夹歪着的转向轴。转向舵机不在腿里
    s=yzp([(LB,-19),(YF,-19),(YF,124),(LB+5,124),(LB,108)],HL)
    s=cut(s,*[f"(box(5, 5, 160, at=(0, 0, 60)) | rot(0, 0, 45) | move({k*HL}, {YF}, 0))" for k in(1,-1)],tl(box(-30,30,-120,60,LTP-.65,LTP+40),BY))
    s=add(s,knob(LB),tl(cyl(7.5,2,'z',0,BY,LTP-.65,64),BY))
    return cut(s,*bcut(),box(-4.5,4.5,LB-3,LB+9,14,72),tl(cyl(AR_+.08,40,'z',0,BY,105.1,64),BY),tl(box(-.7,.7,LB-9,BY,86.5,LTP+3),BY),
       *[tl(q,BY) for y,z in TCL for q in(cyl(2.2,60,'x',0,y,z,24),cyl(4.2,12,'x',14.4,y,z,24),f"(cyl(4.3, 12, axis=x, segs=6, at=(-14, {y}, {z})))")],
       *[cyl(1.25,10,'y',x,LB+3.5,z,24) for x,z in LV])
TCL=((AY-11.5,96.5),(AY-11.5,109),(AY,102.7))    # 夹转向轴的两颗，加一颗横穿过轴的
EAR=[(17.5*k,2) for k in(1,-1)]         # 中轮后盖的两颗螺丝
def wmid():         # 中轮：一个方套从斜梁的下头套进来，端墙上一颗 M8 拧进型材端头
    s=add(knob(LB),xzp([(-12,0),(12,0),(32,15),(66,19.5),(66,MN+H4+3.5),(2,MN+H4+3.5),(2,27),(-12,7)],BY-17.5,BY+17.5),*[cyl(3.6,14,'y',x,LB+7,z,32) for x,z in EAR],*[box(*sorted((k*9,k*17.5)),LB,LB+14,-1.6,5.6) for k in(1,-1)])
    return cut(s,*bcut(),box(7,70,BY-H4-GAP,BY+H4+GAP,MN-H4-GAP,MN+H4+GAP),box(-22,22,LB-9,LB,-20,15.3),cyl(H8,12,'x',4,BY,MN,24),*[cyl(1.25,14,'y',x,LB+5,z,24) for x,z in EAR])
LV=[(7.5,-15),(-7.5,-15),(0,81)]           # 腿后盖的三颗 M3
def cap(): return cyl(12.8,LB-END,'y',0,(LB+END)/2,0,96)
def capcut(): return [cyl(10.4,LB-END-2.4,'y',0,(LB+END+2.5)/2,0,96)]
PR['wleg']=wleg(); PR['wmid']=wmid()
PR['wlid']=cut(add(cap(),cyl(RB,3,'y',0,LB-1.6,0,96),*[cyl(3.6,3,'y',x,LB-1.6,z,32) for x,z in EAR],*[box(*sorted((k*9,k*17.5)),LB-3.1,LB-.1,-1.6,5.6) for k in(1,-1)]),*capcut(),cyl(4.3,20,'x',-13,END+8,0,24),*[cyl(1.7,40,'y',x,LB,z,24) for x,z in EAR])     # 中轮的后盖
PR['slid']=cut(add(xzp(FRONT,LB-3,LB-.1),cyl(RB,2.9,'y',0,LB-1.55,0,96),cap(),yzp([(END,0),(END,12),(LB-3,44),(LB-.1,44),(LB-.1,0)],7.5)),*capcut(),yzp([(END+2.5,0),(END+2.5,11),(LB+1,44.5),(LB+1,0)],5.5),box(-4.6,4.6,LB-9,LB+9,58,70),*[cyl(1.7,20,'y',x,LB-1,z,24) for x,z in LV])      # 腿的后盖：盖住轴头，斜坡里面走线
# 转向座：上面一个方套套进梁的端头，端墙一颗 M8 拧进型材端头，两边各一颗拧进槽里；舵机倒着放在梁正下方（梁就是它的盖子），
# 下面的圆筒装两个轴承。圆筒、舵机、转向轴一起歪 8.4 度。舵机按达盛 60～80 公斤那款的图纸：机身 65×30×48，孔距 75×17
SW=18.5                                 # 方套半宽
def pod():
    yz=lambda P,x0,x1:f"extrude2d([{', '.join(f'({a-65}, {b})' for a,b in P)}], {x0}, {x1}) | rot(90, 0, 0) | rot(0, 0, 90)"
    SHELL=[(-14.4,158),(14.4,158),(23,163.5),(32,169),(38.4,174),(41.5,180),(44,185),(44,216),(-18,216),(-18,184),(-15.5,170)]
    s=add(tl(add(f"(cone(16.3, 18.3, 42, segs=96) | move(0, -65, 137))",cyl(18.3,8,'z',0,-65,161,96),f"(cone(18.3, 14.5, 7, segs=96) | move(0, -65, 168.4))",xzp(SHELL,-79.2,-50.8))),
      f"({yz([(0,160),(14.6,166),(16.2,176),(SW,192),(SW,216),(0,216)],-18,44)} | intersect({xzp(SHELL,-100,-30)}))",
      xzp([(-31,210.3),(-19,205),(44,205),(48,209),(48,241.4),(43,241.4),(43,236.5),(-14,236.5),(-17.5,246.4),(-31,246.4)],-65-SW,-65+SW))
    return cut(s,box(-40,43,-65-H4-GAP,-65+H4+GAP,228-H4-GAP,228+H4+GAP),box(-16.5,43,-65-H4-GAP,-65+H4+GAP,225,260),
      tl(add(box(-9.1,34.9,-75.3,-54.7,176.9,216.2),box(-15.8,41.8,-75.3,-54.7,185.1,216.2),cyl(10.9,56,'z',0,-65,185.2,64),*[cyl(9.4,1.2,'z',0,-65,z,64) for z in(121,152.3)],cyl(BO+.05,5,'z',0,-65,155.1,96),cyl(7.6,60,'z',0,-65,135,96),cyl(BO+.05,5.72,'z',0,-65,117.86,96))),
      box(-10.9,34.9,-65,-52.3,177.5,216),box(-15.8,41.8,-65,-52.3,189.2,216),                # 舵机往上提的时候往外让一点
      *[tl(cyl(1.25,9.5,'z',x,-65+y,181.5,24)) for x,y in SVH],tl(cyl(2.2,60,'y',0,-65,160.3,24)),
      cyl(H8,12,'x',46,-65,228,24),cyl(H8,60,'y',HSX,-65,228,24),box(-32,-14,-68,-62,211.8,216),box(-20,-14,-68,-62,203,216))
HSX=34                                 # 两边那颗 M8 离转向轴
SVH=[(x,y) for x in(-12,38) for y in(-5.67,5.67)]
PR['fixed']=pod()
PR['coup']=cut(cyl(10.6,11.9,'z',0,-65,164.95,64),cyl(AR_+.15,10.2,'z',0,-65,161.9,64),cyl(3,20,'z',0,-65,168,48),box(-1.74,1.74,-80,-50,158,162.6),*[cyl(1.3,5.4,'z',a,-65+b,170,24) for a,b in((8.4,0),(-8.4,0),(0,8.4),(0,-8.4))])
BZ1,BZ2=116+BWD/2,152.65+BWD/2             # 下、上轴承的中心高
MT={'servo2':cut(add(box(-8.75,34.6,-75,-55,177.1,209.1),box(-14.6,40.4,-75,-55,185.2,188.5)),*[cyl(1.65,6,'z',x,-65+y,187,24) for x,y in SVH]),'horn2':cyl(10,5.9,'z',0,-65,174),'shaft2':cut(cyl(AR_,81.3,'z',0,-65,125.85),cyl(5/2/S+.01,30,'y',0,-65,160.3,24),cyl(2.2,30,'x',0,-65,102.7,24)),'brg2':cut(add(cyl(BO,BWD,'z',0,-65,BZ1),cyl(BO,BWD,'z',0,-65,BZ2)),cyl(AR_,80,'z',0,-65,135)),
    'pin2':cyl(5/2/S,28/S,'y',0,-65,160.3,24),'shim2':cut(cyl(25/2/S,1/S,'z',0,-65,157.7,64),cyl(AR_+.05,9,'z',0,-65,157,64)),
    'htyre':cyl(HR,2*HW2-2,'y',0,0,0,80)+' | bevel(outer_rim, 8, segs=3) | add('+cyl(45,2*HW2,'y',0,0,0,64)+')','waxle':cut(cyl(AXR,AXL,'y',0,-HW2-AXL/2,0,64),box(AXF/2,20,-99,-HW2-4,-20,20),box(-20,-AXF/2,-99,-HW2-4,-20,20))}
WM=[('waxle','steel'),('wlid','orange')]
wscr=lambda: [(f'wc{i}',bolt('x',0,y,CLZ,8.4,-8,L35,rn=3.7,nut=4),'steel') for i,y in enumerate(CLY)]
# ---------------- 整车各组 ----------------
def wheel_show():
    '''网页用的轮子：充气宽胎 + 黑色电机壳'''
    n=22;L=[f"(box(3.2, 25, 5, at=(0, {y}, {HR})) | rot(0, 0, {32 if y>0 else -32}) | rot(0, {i*360/n+d}, 0))" for i in range(n) for y,d in((12.5,0),(-12.5,8.2))]
    tyre=cut(cyl(HR,2*HW2-1,'y',0,0,0,96)+' | bevel(outer_rim, 11, segs=5)',cyl(55,100,'y',0,0,0,72),*L)
    hub=cut(add(cyl(55,2*HW2-8,'y',0,0,0,72),cyl(45,2*HW2,'y',0,0,0,72)),cut(cyl(50,3,'y',0,HW2-1.5,0,72),cyl(47,9,'y',0,HW2-1.5,0,64)),cut(cyl(14,2,'y',0,HW2-.5,0,48),cyl(12.5,9,'y',0,HW2,0,48)),*[cyl(2.2,3,'y',38*math.cos(math.radians(k*60)),HW2-.5,38*math.sin(math.radians(k*60)),16) for k in range(6)])
    return tyre,hub
SHOW=wheel_show()
def show(P):
    '''把零件表里的光轮子换成好看的轮子'''
    o=[]
    for n,e,m in P:
        if n.endswith('tyre'):
            q=e[len('_htyre'):];o+=[(n,SHOW[0]+q,'rubber'),(n[:-4]+'rim',SHOW[1]+q,'black')]
        else: o.append((n,e,'teal' if n.startswith('pan') else m))
    return o
def corner_file(): return open(os.path.join(HERE,'..','车轮角','零件.sculta'),encoding='utf8').read()+open(os.path.join(HERE,'..','车轮角','对照件.tail'),encoding='utf8').read()
CM=['tyre']
UP=[]
STEER=['flange','adapter','tyre','servo','brg']
TOP=[('servo','servo2','black',0),('brg','brg2','steel',0),('horn','horn2','alu',1),('coupler','coup','red',1),('shaft','shaft2','steel',1),('pin','pin2','steel',1),('shim','shim2','steel',1),('housing','fixed','blue',0)]      # 名字, 模型, 颜色, 是否跟着腿转
def groups(steer=0):
    """返回 {组: [(名字,表达式,材质)]}，左侧；组 bogie / rocker / body"""
    g={'bogie':[],'rocker':[],'body':[]}
    mats=dict(tyre='rubber',motor='steel',flange='steel',shaft='steel',brg='steel',servo='black',horn='alu',bracket='orange',legtop='orange',housing='blue',tower='green',coupler='red',adapter='yellow')
    for grp,x in(('bogie',XF),('rocker',XR)):
        for m in CM:
            e='_h'+m+(f' | move(0, 0, {LIFT})' if m in UP else '')
            if m in STEER: e+=spin(steer,BY)
            g[grp].append((f"{'f' if x>0 else 'r'}_{m}",e+f" | move({x}, {YW}, {WR})",mats[m]))
        f='f' if x>0 else 'r';T=spin(steer,BY)+f" | move({x}, {YW}, {WR})"; TA=spin(steer,-65)+f" | move({x}, {YA}, {WR})"
        K=K1='' if x>0 else ' | scale(-1, 1, 1)'
        g[grp]+=[(f'{f}_leg','_wleg'+K1+T,'orange')]+[(f'{f}_leg{n}','_'+n+K+T,c) for n,c in WM if n!='wlid']+[(f'{f}_leg{n}',e+K+T,c) for n,e,c in wscr()]
        g[grp]+=[(f'{f}_legslid','_slid'+T,'orange')]+[(f'{f}_legsl{i}',bolt('y',a_,0,z_,LB-3,LB,10,rs=1.2,nut=0,hh=2)+T,'steel') for i,(a_,z_) in enumerate(LV)]
        T0=f" | move({x}, {YA}, {WR})"
        g[grp]+=[(f'{f}_{n}',(tl('_'+e) if n!='housing' else '_'+e)+K+(TA if q else T0),c) for n,e,c,q in TOP]
        g[grp]+=[(f'{f}_legtc{i}',bolt('x',0,y,z,8.4,-8,L35,rn=3.7,nut=4)+tls(BY)+K+T,'steel') for i,(y,z) in enumerate(TCL)]+[(f'{f}_sv{i}',bolt('z',x_,-65+y_,0,188.6,185,10,rs=1.2,nut=0,hh=2)+tls()+K+T0,'steel') for i,(x_,y_) in enumerate(SVH)]
        g[grp]+=[(f'{f}_he',m8('x',0,-65,228,48,1,25)+K+T0,'steel')]+[(f'{f}_hs{i}',m8('y',HSX,0,228,-65+s*SW,s)+K+T0,'steel') for i,s in enumerate((1,-1))]
    for m in('tyre',): g['bogie'].append((f"m_{m}",f"_h{m} | move(0, {YW}, {WR})",mats[m]))
    mw=f" | rot(0, -45, 0) | move(0, {YW}, {WR})"
    g['bogie']+=[('m_mid','_wmid'+mw,'orange'),*[('m_'+n,f"_{n}"+mw,c) for n,c in WM],*[('m_'+n,e+mw,c) for n,e,c in wscr()],*[(f'm_wl{i}',bolt('y',x,0,z,LB-3.1,LB,10,rs=1.2,nut=0,hh=2)+mw,'steel') for i,(x,z) in enumerate(EAR)],('m_he',m8('x',0,BY,MN,2,-1,25)+mw,'steel'),
      ('beam',bg(p40('斜梁',MA+7,MA+7+270,-JO)),'alu'),('bblock',bg('_bblock'),'blue'),*[(f'b8_bb{i}',bg(m8('z',d,0,0,-JO-H4-4,-1)),'steel') for i,d in enumerate(BBX)],
      *[(f'jshim{i}',cut(cyl(28/2/S,.68,'y',BX,YR+s*12.97,BZ,48),cyl(AR_+.05,40,'y',BX,YR,BZ,48)),'steel') for i,s in enumerate((1,-1))],
      ('ftube',f"{p40('前短梁',EX+8,EX0)} | move(0, {YR}, {PZ})",'alu'),('sealf',strip(EX+54,EX0-.5),'black'),('ep_o',ef(eplate(1)),'alu'),('ep_i',ef(eplate(-1)),'alu')]
    g['bogie']+=[(f'b8_e{q}{k}',ef(m8('y',x,0,z,s*(H4+PT),s)),'steel') for s,q in((1,'o'),(-1,'i')) for k,(x,z) in enumerate(EP8)]
    g['rocker']+=[('top',f"{p40('后梁',EX1,PX-23)} | move(0, {YR}, {PZ})",'alu'),('sealr',strip(EX1+.5,PX-AT[1]-9,EX1+76,PX-AT[1]-9),'black'),('down',el(arm(p40('下折臂',23,23+85/S))),'alu'),
      ('rp_o',el(rplate(1)),'alu'),('rp_i',el(rplate(-1)),'alu'),('pclamp',el('_pclamp'),'green'),('jshaft',cyl(AR_,70/S,'y',BX,YR,BZ),'steel'),
      *[(f'jcol{i}',cut(cyl(40/2/S,10/S,'y',BX,YR+s*(H4+PT+5/S+.05),BZ,64),cyl(AR_+.02,60,'y',BX,YR,BZ,48),box(BX-.6,BX+.6,YR-40,YR+40,BZ,BZ+20)),'steel') for i,s in enumerate((1,-1))],
      *[(f'stop{k}',el(f"_stopb | move({x}, 0, {z})"),'orange') for k,(x,z) in enumerate(JH)],('tube',cut(cyl(15,YR+16.5-47.5,'y',PX,(YR+16.5+47.5)/2,PZ),cyl(12,150,'y',PX,102.25,PZ)),'steel'),
      # 主转轴两头都挡住：里头锁紧环 45×75×18 加垫片，外头一截 50 水管顶住折角板
      ('tcol',cut(add(cyl(25,12,'y',PX,55.2,PZ,96),cyl(50/2/S,.7,'y',PX,61.5,PZ,96)),cyl(15.05,30,'y',PX,55,PZ,96),box(PX-.7,PX+.7,40,61.1,PZ,PZ+40)),'steel'),
      ('tslv',cut(cyl(50/2/S,TSL,'y',PX,112.1+TSL/2,PZ,96),cyl(15.2,30,'y',PX,122.2,PZ,96)),'yellow')]
    g['rocker']+=[('b_pin',el(bolt('x',0,0,35,15,-15,45)),'steel')]+[(f'b_ra{k}',el(bolt('y',x,0,z,-H4-PT,H4+PT,35)),'steel') for k,(x,z) in enumerate(EH)]+[(f'b_st{k}',el(bolt('y',x,0,z,-H4-PT,H4+PT,35)),'steel') for k,(x,z) in enumerate(JH)]
    g['rocker']+=[(f'b8_r{q}{k}',el(m8('y',x,0,z,s*(H4+PT),s)),'steel') for s,q in((1,'o'),(-1,'i')) for k,(x,z) in enumerate(RP8)]
    x0,x1=BC-BL/2,BC+BL/2
    b=g['body']
    zm=(Z0+Z1)/2
    for s,t in((1,'l'),(-1,'r')):
        b.append((f'bl_{t}',btube('车身前后方向的梁','x',BL,BC,s*102,Z0+10,4),'alu'));b.append((f'tl_{t}',btube('','x',BL,BC,s*102,Z1-10),'alu'))
        for k,(x,d) in enumerate(((x0+10,1),(PX-41,-1),(PX+41,1),(x1-10,-1))):
            b.append((f'v{k}_{t}',btube('车身立柱','z',115,x,s*102,zm,8),'alu'))
            b+=[(f'jv{k}{u}_{t}',corner_br('xz',x+d*10.05,s*102,(Z1-20.05 if u else Z0+20.05),d,-1 if u else 1),'steel') for u in(0,1)]
        b.append((f'bearing_{t}','_bearing'+(' | scale(1, -1, 1)' if s<0 else ''),'blue'))
        b+=[(f'bbr{i}_{t}',bolt('y',PX+a,0,PZ+dz,s*87.2,s*94,10,nut=0),'steel') for i,(a,dz) in enumerate(BB)]
    for k,(x,z) in enumerate(((x0+10,Z0+10),(x1-10,Z0+10),(x0+10,Z1-10),(x1-10,Z1-10),(DX-25,Z1-10),(DX+25,Z1-10),(31,278),(145,278))):
        b.append((f'c{k}',btube('车身左右方向的梁','y',184,x,0,z,8),'alu'))
        for s in(1,-1): b.append((f'jc{k}{s}',corner_br('xy',x+10.05,s*91.95,z,1,-s) if k in(0,4,5) else corner_br('yz',x,s*91.95,z+(10.05 if k<2 else -10.05),-s,1 if k<2 else -1),'steel'))
        sy=(33,-33) if k in(4,5) else (36,-36) if k==3 else (6*GP,-6*GP) if k in(6,7) else ()
        for y in sy: hd={3:366,4:366,5:366,6:290,7:290}[k];b.append((f'bs{k}{y}',bolt('z',x,y,0,hd-(1.6 if k<6 else 0),z,10 if k<6 else 8,nut=0),'steel'))
    b+=[('dbase','_dbase','blue'),('dshaft',cyl(AR_,52,'z',DX,0,373),'steel'),('dcol',cut(add(cyl(40/2/S,10,'z',DX,0,354.2,64),cyl(25/2/S,.7,'z',DX,0,359.6,64)),cyl(AR_+.05,30,'z',DX,0,355,64),box(DX,DX+20,-.7,.7,340,359.1)),'steel'),('camera','_cam','orange')]
    btube('车顶平衡杆','y',2*LY+20,DX,0,DZ,1)
    b+=[('nuc',box(45,123,-80,-5,290.1,324),'black'),('batt',box(BTX-30,BTX+30,-87,87,205.1,252),'red'),('multi',multi(),'alu'),
      ('brain',box(24,91,10,57,290.1,304),'green'),('pi',box(94,153,10,49,290.1,307),'red'),*[(f'rc{k}',box(-140,-47,y-20,y+20,205.1,228),'red') for k,y in((1,-55),(2,0),(3,55))]]      # 都是占位的方块
    # 面板：3 毫米 PC 板，M6×12 扁圆头螺丝拧进 3030 的槽。轴孔每边留 1 毫米，孔边贴泡棉
    hole=lambda s: cut(box(x0,x1,*((112.1,114) if s>0 else (-114,-112.1)),Z0,Z1),cyl(17.4,20,'y',PX,s*113,PZ,96))
    fb=lambda ax,x,y,z,h,s: bolt(ax,x,y,z,h,h-s,8,nut=0,hh=3.3/S,rh=10.5/2/S)
    b+=[(f'ps{q}{i}',fb('y',x,0,z,s*114,s),'steel') for q,s in(('l',1),('r',-1)) for i,(x,z) in enumerate(PSS)]
    b+=[(f'ps{q}{i}',fb('x',0,y,z,x,s),'steel') for q,s,x in(('f',1,x1+2),('b',-1,x0-2)) for i,(y,z) in enumerate(PSE)]
    b+=[(f'pso{i}',fb('z',x,y,0,Z0-2.1,-1),'steel') for i,(x,y) in enumerate(PSO)]+[(f'pst{i}',fb('z',x,y,0,Z1+2,1),'steel') for i,(x,y) in enumerate(PST)]
    # 车顶前盖：压在后半块顶板上 12 毫米，底下一圈 3 毫米泡棉，4 颗手拧螺丝。不用拆相机：松开螺丝，抬一点，往后滑，就能拿走
    b+=[(f'th{i}',bolt('z',x,y,0,Z1+4,Z1,14.8/S,nut=0,hh=11.2/S,rh=16/2/S),'black') for i,(x,y) in enumerate(PTH)]
    b+=[('foam',cut(box(20.2,x1,-112,112,Z1+.1,Z1+2.05),box(0,128,-98,98,Z1-1,Z1+5),box(CAMX-10,x1+1,-45,45,Z1-1,Z1+5),*[cyl(2.2,9,'z',x,y,Z1,24) for x,y in PTH]),'black')]
    drill=lambda e,ax,Q: cut(e,*[cyl(6.6/2/S,30,ax,*q,24) for q in Q])
    b+=[('pan_l',drill(hole(1),'y',[(x,113,z) for x,z in PSS]),'alu'),('pan_r',drill(hole(-1),'y',[(x,-113,z) for x,z in PSS]),'alu'),('pan_f',drill(box(x1+.1,x1+2,-114,114,Z0,Z1),'x',[(x1,y,z) for y,z in PSE]),'alu'),('pan_b',drill(box(x0-2,x0-.1,-114,114,Z0,Z1),'x',[(x0,y,z) for y,z in PSE]),'alu'),('pan_bot',drill(box(x0,x1,-112,112,Z0-2.1,Z0-.1),'z',[(x,y,Z0) for x,y in PSO]),'alu'),
      ('pan_t1',drill(cut(box(x0,19.9,-112,112,Z1+.1,Z1+2),box(DX-33.7,DX+33.7,-41.7,41.7,Z1-1,Z1+5)),'z',[(x,y,Z1) for x,y in PST]),'alu'),('pan_t2',drill(cut(box(12,x1,-112,112,Z1+2.1,Z1+4),box(CAMX-11,x1+1,-46,46,Z1-1,Z1+5)),'z',[(x,y,Z1) for x,y in PTH]),'alu')]
    return g
# 面板螺丝的位置（都正好在型材的槽中间）
PSS=[(x,z) for x in(-150,-10,130) for z in(Z0+10,Z1-10)]      # 左右两块，各 6 颗
PSE=[(y,z) for y in(80,-80) for z in(Z0+10,Z1-10)]             # 前后两块，各 4 颗
PSO=[(x,y) for x in(-135,-10,115) for y in(102,-102)]         # 底板 6 颗
PST=[(x,y) for x in(-150,0) for y in(102,-102)]              # 后半块顶板 4 颗
PTH=[(x,y) for x in(40,105) for y in(102,-102)]              # 前盖 4 颗手拧的
LY=122; ARM=EYE-PZ; LINK=PX-DX
def eye(a): r_=math.radians(a);return PX+ARM*math.sin(r_),PZ+ARM*math.cos(r_)
def diff(roc):
    '''左摇臂转 roc 度 -> (平衡杆转角, 右摇臂角)。两根拉杆长度不变'''
    def f(a,s,y): r_=math.radians(y);bx=DX-s*LY*math.sin(r_);by=s*LY*math.cos(r_);ex,ez=eye(a);return math.dist((bx,by,EYE),(ex,s*LY,ez))-LINK
    def sol(g,lo,hi):
        a=g(lo)
        for _ in range(60):
            m=(lo+hi)/2
            if (g(m)>0)==(a>0): lo=m
            else: hi=m
        return lo
    y=sol(lambda y:f(roc,1,y),-35,35);return y,sol(lambda a:f(a,-1,y),-45,45)
BARH=[('z',130,0),('z',-130,0),('x',32,0),('x',-32,0)]
def linkage(roc):
    y,ar=diff(roc);out=[];R_=f" | move({-DX}, 0, 0) | rot(0, 0, {y}) | move({DX}, 0, 0)"
    out+=[('dtop','_dtop'+R_,'red'),('bar',btube('','y',2*LY+20,DX,0,DZ,None,BARH)+R_,'alu')]
    out+=[(f'bar_b{q}{k}',bolt('x',0,q,DZ,DX+k*18,DX+k*6,12,nut=0)+R_,'steel') for q in(32,-32) for k in(1,-1)]+[('bar_bc',bolt('y',DX+12.5,0,388,15,-15,35)+R_,'steel')]
    for s,a in((1,roc),(-1,ar)):
        r_=math.radians(y);B=(DX-s*LY*math.sin(r_),s*LY*math.cos(r_),EYE);ex,ez=eye(a);A=(ex,s*LY,ez);d=[A[i]-B[i] for i in range(3)];L=math.hypot(*d)
        pit=-math.degrees(math.asin(d[2]/L));yaw=math.degrees(math.atan2(d[1],d[0]))
        out+=[(f'rod{s}',f"{cyl(4,L-16,'x',L/2,0,0)} | rot(0, {pit}, 0) | rot(0, 0, {yaw}) | move({B[0]}, {B[1]}, {B[2]})",'steel'),(f'eb{s}',cyl(8,7,'z',*B),'steel'),(f'ea{s}',cyl(8,6.9,'y',*A),'steel')]
    return out
MAT=dict(rubber='(0.14,0.14,0.15)',steel='(0.7,0.73,0.76)',alu='(0.77,0.79,0.81)',black='(0.12,0.14,0.17)',orange='(0.23,0.26,0.3)',blue='(0.12,0.31,0.55)',green='(0.12,0.31,0.55)',red='(0.88,0.39,0.12)',yellow='(0.56,0.59,0.62)',teal='(0.17,0.65,0.61)')
def header():
    return corner_file()+'\n'+'\n'.join(f"_{k} = {v}" for k,v in [*PR.items(),*MT.items()])+'\n'
