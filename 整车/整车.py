"""火星车整车模型：唯一的尺寸来源。生成 sculta 模型、切割清单、板子图。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米。"""
import re,os,math
HERE=os.path.dirname(os.path.abspath(__file__))
WR=85; YW=236; YR=145; YS=171          # 轮半径 / 轮中心 / 悬挂型材 / 转向轴 离车中线
XF,XR=260,-300                         # 前、后转向轴
# 悬挂外形照 JPL 原版：后梁水平通到主转轴，折 45 度往下，斜梁和它垂直，四条腿一样长
PX,PZ=-10,313                          # 主转轴 = 后梁和下折臂的交点
LIFT=124; ZT=WR+104+LIFT               # 四个固定座里的管子中心高 = PZ
EX=176                                 # 前折角的交点 x（z 也是 PZ）
R2=math.sqrt(.5)
SR=(EX-PX)*R2                          # 主转轴到斜梁中心线的垂距 131.5
JO=28; SB=SR-JO                        # 关节轴比斜梁中心高 28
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
TW=1.5; BW_=TW; TUBES=[]                       # (名称, 长, 每车数量, 横穿孔, 竖穿孔)
def tube(name,axis,L,cx,cy,cz,n,hy,hz=(),hx=()):
    if n and not any(t[0]==name for t in TUBES): TUBES.append((name,L,n,tuple(hy)+tuple(hx),tuple(hz)))
    i=20-2*TW;d={'x':(L,20,20),'z':(20,20,L)}[axis];q={'x':(L+2,i,i),'z':(i,i,L+2)}[axis]
    p=lambda o:(cx+o,cz) if axis=='x' else (cx,cz+o)
    return cut(f"box({d[0]}, {d[1]}, {d[2]}, at=({cx}, {cy}, {cz}))",f"box({q[0]}, {q[1]}, {q[2]}, at=({cx}, {cy}, {cz}))",
      *[cyl(2.2,30,'y',p(o)[0],cy,p(o)[1],24) for o in hy],*[cyl(2.2,30,'z',cx+o,cy,cz,24) for o in hz],*[cyl(2.2,30,'x',cx,cy,cz+o,24) for o in hx])
BT=[]                                  # 车身管: (名称, 长, 每车数量, [(孔方向, 离中点, 大孔在哪面)])
def btube(name,axis,L,cx,cy,cz,n=None,H=()):
    '''H: (孔方向, 沿管偏移, 大孔面 +1/-1/0 无, 另一方向偏移)；大孔 9 毫米让螺丝头沉进管里'''
    if n and not any(t[0]==name for t in BT): BT.append((name,L,n,tuple(H)))
    k='xyz'.index(axis);c=[cx,cy,cz];C=[]
    sz=lambda a,b:tuple(a if i==k else b for i in range(3))
    for d,o,big,*q in H:
        if big=='R': C.append(cyl(3,4,'z',*(cx+(o if k==0 else 0),cy+(o if k==1 else 0),cz+9),24));continue   # 只在上面打 6 毫米孔装拉铆螺母
        p=list(c);p[k]+=o;j='xyz'.index(d)
        if q: p[3-k-j]+=q[0]
        C.append(cyl(2.2,30,d,*p,24))
        if big: p[j]+=big*9.2;C.append(cyl(4.5,3,d,*p,24))
    return cut(f"box({', '.join(map(str,sz(L,20)))}, at=({cx}, {cy}, {cz}))",f"box({', '.join(map(str,sz(L+2,20-2*BW_)))}, at=({cx}, {cy}, {cz}))",*C)
def bolt(axis,x,y,z,h,n,ln,rs=2,nut=5,rn=4,hh=4):           # M4：h=头下平面 n=螺母贴合面 ln=螺丝长；x/y/z 里沿轴那个不用
    s=1 if h>n else -1;c=lambda r,a,b:cyl(r,abs(a-b),axis,*{'x':((a+b)/2,y,z),'y':(x,(a+b)/2,z),'z':(x,y,(a+b)/2)}[axis],24)
    return add(c(rs,h,h-s*ln),c(3.5,h,h+s*hh),*([c(rn,n,n-s*nut)] if nut else []))
def rivnut(x,y,z): return cut(add(cyl(4.5,.8,'z',x,y,z+.4,24),cyl(2.95,11,'z',x,y,z-5,24)),cyl(2,30,'z',x,y,z,24))
RP=lambda x,y,z:cyl(5,2,'z',x,y,z,32)       # 打印件底面给拉铆螺母帽让位
HA=(23,-23)                            # 每个夹紧处统一：横穿 ±23，竖穿 0
AH=(31,50,68)                          # 下折臂和斜梁前端：螺丝离折角交点
AR=(31,91); AF=(30,47); EHH=16       # 后梁 / 前短梁：螺丝离折角交点；折角板在内侧螺丝处的半高
FL=94; FC=246-XF                       # 前短梁长、中点相对转向轴
HF=[EX+a-246 for a in AF]+[XF+d-246 for d in(-23,23)]
bg=lambda e:f"{e} | rot(0, -45, 0) | move({BX}, {YR}, {BZ})"      # 斜梁坐标：原点=关节，X=斜梁往前上方
el=lambda e:f"{e} | move({PX}, {YR}, {PZ})"                       # 主转轴折角坐标
ef=lambda e:f"{e} | scale(-1, 1, 1) | move({EX}, {YR}, {PZ})"      # 前折角 = 主折角左右翻过来
arm=lambda e:f"{e} | rot(0, 45, 0)"                               # 沿下折臂的坐标（X=离交点距离）
STZ=11.5                               # 限位螺栓离关节多高：斜梁转到约 30 度时顶住（模拟：20 度只能过 15 厘米坎，30 度能过 20 厘米）
BX0=-169; BZB=238                      # 官方电机板：左后角 x、板底高
brd=lambda X,Y:(BX0+X,11-Y)            # 官方板坐标 -> 车身坐标
POST=[brd(*q) for q in((216,4),(216,96),(125,-74),(90,-74))]; POSTB=[brd(*q) for q in((4,4),(4,96))]
# ---------------- 打印件 ----------------
PR={}
# 中轮支架：套住电机，直接夹在型材侧面和顶面（轮子坐标系同车轮角）
def mid():      # 原点=中轮轴，X=斜梁方向；装车时转 -45 度
    s=add(cyl(24,30,'y',0,-39,0,96),box(-24,24,-80,-50,-24,24),box(-30,30,-81,-66,8,MN+16),box(-30,30,-101,-55,MN+10.2,MN+16))
    return cut(s,cyl(19,80,'y',0,-69,0,96),cyl(11.2,20,'y',0,-24,0,96),*[cyl(1.7,20,'y',a,-24,b,24) for a in(9.9,-9.9) for b in(9.9,-9.9)],
      *[cyl(2.2,60,'y',x,-70,MN,24) for x in HA],*[cyl(4.2,30,'y',x,-51,MN,24) for x in HA])
PR['mid']=mid()
# 关节轴承座：坐在前中梁上，两个 6901 轴承，轴沿 Y
def bblock():   # 原点=关节，X=斜梁方向，管子中心在 z=-28；y 离悬挂中心
    s=add(box(-34,34,-13,13,-17.8,-11),cyl(18,26,'y',0,0,0,96),box(-18,18,-13,13,-17.8,0),box(-34,34,10.2,15,-37,-11),box(-34,34,-15,-10.2,-37,-11))
    return cut(s,cyl(12.05,6.1,'y',0,10,0,96),cyl(12.05,6.1,'y',0,-10,0,96),cyl(9.5,40,'y',0,0,0,96),*[cyl(2.2,60,'y',d,0,-JO,24) for d in HA])
PR['bblock']=bblock()
# 关节侧板：两片夹住下折臂，下端挂关节轴（同一坐标）
def fork(s):
    B=lambda a,b,y0,y1,c,d:box(a,b,*sorted((s*y0,s*y1)),c,d)
    q=add(xzp([(-13,62.5),(13,62.5),(20,36),(55,STZ+7),(55,STZ-7),(19,-1),(-19,-1),(-55,STZ-7),(-55,STZ+7),(-20,36)],*sorted((s*16,s*24))),cyl(20,8,'y',0,s*20,0,96),B(-13,13,13.1,17,27,62.5),B(-55,55,16,24,STZ-7,STZ+7))
    return cut(q,*[cyl(2.2,60,'y',d*48,s*20,STZ,24) for d in(1,-1)],cyl(6.1,60,'y',0,s*20,0,96),*[cyl(2.2,60,'y',0,s*20,SB-a,24) for a in AH[1:]],
      *[cyl(5.6,8.4,'y',x,s*24,z,32) for x,z in((0,SB-AH[1]),(0,SB-AH[2]),(48,STZ),(-48,STZ))],B(-1,1,15,25,-30,0),cyl(2.2,60,'x',0,s*20,-13,24))
PR['fork_out']=fork(1); PR['fork_in']=fork(-1)
# 管内撑块：防止螺丝把方管夹扁
PW=20-2*TW-.4
PR['plug_a']=cut(box(-35,35,-PW/2,PW/2,-PW/2,PW/2),*[cyl(2.2,30,'y',o,0,0,24) for o in HA],cyl(2.2,30,'z',0,0,0,24))
def plug(L,hs,vs=()): return cut(box(-L/2,L/2,-PW/2,PW/2,-PW/2,PW/2),*[cyl(2.2,30,'y',o,0,0,24) for o in hs],*[cyl(2.2,30,'z',o,0,0,24) for o in vs])
PR['plug_d']=plug(54,[a-51 for a in AH])          # 折臂、斜梁前端
PR['plug_r']=plug(76,(-30,30))                    # 后梁前端
PR['plug_f']=plug(93,HF,(XF-246,))                # 前短梁整根
PR['plug_l']=plug(32,(-7,7))                      # 立柱两头
# 车身管内接头（长轴沿 X），只有三种：K 撑块（梁角、梁中通用）；M 中立柱；E 管端藏螺母
h_=(20-2*BW_-.4)/2;rec=lambda d,o:[cyl(2.2,30,d,o,0,0,24)]+[cyl(4.2,6.4,d,o,*((s*8.8,0) if d=='y' else (0,s*8.8)),24) for s in(1,-1)]
bx=lambda a,b:box(a,b,-h_,h_,-h_,h_)
PR['j_k']=cut(bx(-9.5,18),*rec('y',-4),*rec('z',4))
PR['j_e']=cut(bx(-26,0),*[box(-27,-13.5,-9,9,*((4.8,9) if s>0 else (-9,-4.8))) for s in(1,-1)],cyl(2.2,40,'x',-10,4,0,24),box(-11.7,-8.2,4-3.65,4+3.65,-4.1,h_+1),cyl(2.2,30,'y',-20,0,0,24))
# 折角铝板 3 毫米：主转轴处和前折角同一种外形，只是水平那臂长短不同。坐标：交点为原点，水平臂朝 -X
EH=((-10,-26),(15,21))                 # 中间块的两颗螺丝
ED=33                                  # 折角处圆盘半径
def eline(A,A2=76):
    n=10*R2;d=A2*R2;f=math.radians
    arc=lambda a,b,k:[(ED*math.cos(f(a+(b-a)*i/k)),ED*math.sin(f(a+(b-a)*i/k))) for i in range(k+1)]
    q=min(A-6,64)
    a1=arc(128,8,14); a2=arc(262,232,4)     # 上面大圆弧；下面夹角里的小圆弧
    return [(-A,10),(-q,10),*a1,(d+n,n-d),(d-n,-d-n),*a2,(-q,-10),(-A,-10)]
def eholes(H): return [(-a,0) for a in H]+[(a*R2,-a*R2) for a in AH]+list(EH)
def eplate(H,s):
    pts=', '.join(f'({x}, {z})' for x,z in eline(max(H)+(9 if H==AR else 6)))
    return cut(f"extrude2d([{pts}], {min(s*-10,s*-13)}, {max(s*-10,s*-13)}) | rot(90, 0, 0)",*([cyl(15.1,40,'y',0,0,0,96)] if H==AR else []),*[cyl(2.2,40,'y',x,0,z,24) for x,z in eholes(H)])     # 前折角板不穿轴，不开大孔
# 主转轴夹座：夹在上梁顶面，抱住 30 管，上面伸出平衡杆拉臂
def pclamp():   # 折角坐标；抱住 30 管，两边夹折角铝板，上面伸出平衡杆拉臂
    q=add(cyl(21.5,19.8,'y',0,0,0,96),cyl(8,19.8,'y',EH[0][0],0,EH[0][1],48),cyl(7.5,19.8,'y',EH[1][0],0,EH[1][1],48),xzp([(-16.5,8),(16.5,8),(9,EYE-PZ+4),(5,EYE-PZ+9),(-5,EYE-PZ+9),(-9,EYE-PZ+4)],-9.9,9.9))
    return cut(q,cyl(15.1,60,'y',0,0,0,96),box(-1,1,-12,12,10,44),cyl(2.2,60,'x',0,0,35,24),*[cyl(2.2,60,'y',x,0,z,24) for x,z in EH],cyl(2.2,60,'y',0,0,EYE-PZ,24),*[xzp([(-11,48),(11,48),(5,EYE-PZ-10),(-5,EYE-PZ-10)],*sorted((s*4,s*12))) for s in(1,-1)])
PR['pclamp']=pclamp()
PR['espacer']=cut(add(cyl(21.5,19.8,'y',0,0,0,96),cyl(8,19.8,'y',EH[0][0],0,EH[0][1],48),cyl(7.5,19.8,'y',EH[1][0],0,EH[1][1],48)),cyl(15.1,60,'y',0,0,0,96),*[cyl(2.2,60,'y',x,0,z,24) for x,z in EH])
# 车身轴承座：夹在两根立柱之间，两个 6806
def bearing():
    X=lambda a,b:(PX+a,PX+b)
    s=add(box(*X(-31,31),95,112,PZ-27,PZ+27),cyl(25.5,12,'y',PX,68,PZ,96),cyl(22,50,'y',PX,87,PZ,96),box(*X(-25,25),62,112,PZ-2.5,PZ+2.5),box(*X(-2.5,2.5),62,112,PZ-25,PZ+25))
    return cut(s,cyl(21.05,7.1,'y',PX,108.5,PZ,96),cyl(21.05,7.1,'y',PX,65.5,PZ,96),cyl(15.8,60,'y',PX,87,PZ,96),*[cyl(18,1,'y',PX,y,PZ,96) for y in(104.9,69.1)],
      *[cyl(1.7,18,'x',PX+a*25,102,PZ+b,24) for a in(1,-1) for b in(-2,-23)],*[cyl(6,40,'y',PX+a*25,105,PZ+b,32) for a in(1,-1) for b in(23,)])
PR['bearing']=bearing()
# 平衡杆转座：底座坐在两根顶横梁上，两个 6901；上件夹住杆
STOPX=23.9                             # 挡墙内面：平衡杆转到约 18 度（摆臂约 20 度）顶住
def dbase():
    s=add(box(DX-33,DX+33,-41,41,360.2,366),cyl(17,19.6,'z',DX,0,360.2+9.8,96),*[box(*sorted((DX+a*STOPX,DX+a*32)),-19,19,360.2,393) for a in(1,-1)])
    return cut(s,cyl(12.05,6.1,'z',DX,0,376.8,96),cyl(12.05,6.1,'z',DX,0,363.2,96),cyl(9.5,40,'z',DX,0,370,96),*[cyl(2.2,40,'z',DX+a*25,b*33,363,24) for a in(1,-1) for b in(1,-1)],*[RP(DX+a*25,b*33,360) for a in(1,-1) for b in(1,-1)],*[cyl(4,4,'z',DX+a*25,b*33,366.4,24) for a in(1,-1) for b in(1,-1)])
PR['dbase']=dbase()
PR['dtop']=cut(add(box(DX-18,DX+18,-22,22,380.6,404),box(DX-18,DX+18,-40,40,396,404),box(DX-18,DX-10.2,-40,40,396,420),box(DX+10.2,DX+18,-40,40,396,420)),cyl(6.1,19.6,'z',DX,0,389.5,96),
  box(DX+4,DX+30,-1,1,380,395.5),cyl(2.2,60,'y',DX+12.5,0,388,24),*[cyl(2.2,60,'x',DX,b*32,DZ,24) for b in(1,-1)])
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
PR['batt_tray']=cut(box(BTX-31,BTX+31,-84,84,205.2,232),box(BTX-28,BTX+28,-81,81,208.2,240),*[box(BTX-40,BTX+40,s*45-12,s*45+12,212,240) for s in(1,-1)],
  *[cyl(2.2,20,'z',BTX,s*68,206,24) for s in(1,-1)],*[cyl(4.2,3,'z',BTX,s*68,208.7,24) for s in(1,-1)],box(BTX-15,BTX+15,-90,-70,214,240),*[box(BTX-22,BTX+22,a,a+34,200,215) for a in(-57,-17,23)][1:2])
# 电脑托板：架在两根横梁上
PR['pc_plate']=cut(add(box(14,155,-62,62,288.2,292),box(12.5,15.5,-62,62,288.2,298),box(133.5,136.5,-62,62,288.2,298),*[box(x-9,x+9,-71,71,288.2,293 if x>100 else 292) for x in(31,145)]),
  *[cyl(2.2,20,'z',x,y,290,24) for x in(31,145) for y in(62,-62)],*[RP(x,y,288) for x in(31,145) for y in(62,-62)],*[box(46+i*29,68+i*29,-50,50,280,300) for i in range(3)],*[box(44,120,s*59.5-1.5,s*59.5+1.5,280,300) for s in(1,-1)])
# 电路板支柱：长的站底板，短的站后横梁，M3 自攻
PR['post_long']=cut(cyl(4,32.6,'z',0,0,205.2+16.3,48),cyl(1.25,60,'z',0,0,220,24))
PR['post_short']=cut(cyl(4,12.6,'z',0,0,225.2+6.3,48),cyl(2.2,8,'z',0,0,227,24),cyl(1.25,20,'z',0,0,235,24))
# 电机防尘罩：套在电机尾巴上，扎带勒紧，下面出线
PR['cap']=cut(cyl(21,55,'y',0,-114,0,96),cyl(18.95,53,'y',0,-113,0,96),box(-4,4,-141,-127,-25,-12),box(-1,1,-105,-80,10,25),cut(cyl(22,4,'y',0,-95,0,96),cyl(20.2,5,'y',0,-95,0,96)))
# ---------------- 竖电机：5840-555B 直角电机塞进腿里（淘宝名扬电机尺寸图，带编码器） ----------------
# 坐标：原点=轮子中心，Z=电机朝上的方向，Y=朝车外。齿轮箱 58×40×27，前后轴套各凸 4.5、安装台各凸 2，轴离下端 20；
# 电机直径 37 长 57，前面和齿轮箱齐平、后面多出 10；编码器 13.5；安装孔 M4 深 7
F=-50                                   # 齿轮箱正面
MY=F-18.5                               # 电机中心面
GBT=-20; GTP=38; ENC=GTP+57+13.5; LB=F-37-1                # LB=后盖内面
wmotor=lambda: add(box(-20,20,F-27,F,GBT,GTP),cyl(9.25,36,'y',0,F-13.5,0,64),*[cyl(3.9,31,'y',x,F-13.5,z,32) for x,z in MS],cyl(18.5,57,'z',0,MY,GTP+28.5,96),cyl(17.5,13.5,'z',0,MY,GTP+63.75,96))
WSH=-5-(F+4.5)                          # 出轴长（从轴套端面量）：买加长轴，长了就锯
MS=[(a*14,GBT+b) for a in(1,-1) for b in(9,49)]      # 齿轮箱正面 4 个 M4
LS=[(a*x,z) for a in(1,-1) for x,z in((23,-8),(23,88))]       # 电机舱后盖
LV=[(a*x,z) for a in(1,-1) for x,z in((12,62),(14.1,168))]        # 舵机舱后盖   # 后盖螺丝 M3 自攻
ZT_=112                                 # 壳的上端
MC=43                                   # 中轮夹座中心离轮轴（沿斜梁）：上下两面都有，翻过来就是另一边
SIDE=lambda:[box(*sorted((k*25,k*30)),-84,-56,a,b) for k in(1,-1) for a,b in((-2,45),(59,97))]   # 两侧浅坑，减重
BOT=-23                                 # 腿的下端：封口，齿轮箱底下留 2.6 毫米壁；下面两个角斜切，斜放的中轮腿才不会太低
CH=lambda:[f"(box(80, 80, 80, at=(0, -65, -71)) | rot(0, {a}, 0))" for a in(45,-45)]
def shell():        # 腿的下半截：后面敞开，电机从后面放进去
    return add(cut(box(-26.5,26.5,LB,F+3,BOT,ZT_),*[f"(box(8, 8, 500, at=(0, 0, 0)) | rot(0, 0, 45) | move({k*26.5}, {F+3}, 0))" for k in(1,-1)]),box(-22,22,F,F+9,-14,34),cyl(13,24,'y',0,F+12,0,96))
def shcut():
    return [*CH(),box(-20.4,20.4,LB-3,F+.2,GBT-.4,GTP+.4),cyl(18.9,ENC-GTP+3,'z',0,MY,(ENC+GTP)/2+.5,96),box(-18.9,18.9,LB-3,MY,GTP-1,ENC+2),cyl(9.8,5.2,'y',0,F+2.4,0,64),*[cyl(4.4,2.6,'y',x,F+1.1,z,32) for x,z in MS],cyl(4.6,60,'y',0,F+25,0,48),cyl(8.05,5.1,'y',0,F+21.5,0,96),
      *[cyl(2.2,20,'y',x,F+5,z,24) for x,z in MS],*[cyl(4,8,'y',x,F+10,z,24) for x,z in MS],*[cyl(1.25,14,'y',x,LB+6,z,24) for x,z in LS]]
# 转向：舵机装在腿里、电机上面，跟着腿一起转；转向轴不动，夹在方管旁的固定座上。腿靠两个 6901 绕轴转，舵机出轴拧着轴，腿就转
SVB=111; SVT=SVB+40.5                    # 舵机底、出轴端面
CP0=158; CP1=175.2; LT=214               # 连接套下端、上端（=下轴承底面）、腿顶
# 外形：正面看下宽上窄一条线，侧面看像小腿肚（里面是舵机），前面两条棱倒角
OUTL=[(-26.5,BOT),(26.5,BOT),(26.5,96),(20,126),(20,178),(-20,178),(-20,126),(-26.5,96)]
yzp=lambda P,w:f"extrude2d([{', '.join(f'({a}, {b})' for a,b in P)}], {-w}, {w}) | rot(90, 0, 0) | rot(0, 0, 90)"
edge=lambda x,y,c:[f"(box({c}, {c}, 500, at=(0, 0, 0)) | rot(0, 0, 45) | move({k*x}, {y}, 0))" for k in(1,-1)]
HW=16.5                                 # 细腿半宽
tilt=lambda e:f"(({e}) | rot(0, -45, 0))"                   # 电机舱：前轮的朝后上方斜 45 度，后轮的左右翻过来
POD=117                                 # 电机舱封口端
def pod(): return add(shell(),box(-26.5,26.5,LB,F+3,ZT_-1,POD))
def wleg():         # 前后四个角：细腿 + 斜着的电机舱，一个件。这是左前/右后用的；右前/左后是镜像
    e=lambda y,c,x=HW:edge(x,y,c)
    blade=cut(xzp([(HW,20),(HW,184),(-HW,184),(-HW,112),(-46,83.5),(-10,46)],LB,F+3),*e(F+3,6))
    calf=cut(yzp([(-62,92),(-47,92),(-24.5,112),(-24.5,152),(-46,182),(-62,182)],HW-1.5),*edge(HW-1.5,-24.5,7))
    s=add(tilt(pod()),blade,calf,cyl(16.5,LT-170,'z',0,-65,(LT+170)/2,96))
    return cut(s,*[tilt(c) for c in shcut()],tilt(box(8,42,-84.5,-78,40,52)),box(-9,9,LB-3,-76,55,112),box(-11.5,11.5,LB-3,-53,69,109.5),
      box(-10.3,10.3,-75.3,-34.7,SVB-1,SVT+.3),box(-10.3,10.3,-60,-27.6,138.2,141.3),box(-11.6,11.6,LB-3,-75,108,CP1),
      cyl(11.6,CP1-SVT-.1,'z',0,-65,(CP1+SVT+.1)/2,96),box(-11.6,11.6,LB-3,-65,SVT+.1,CP1),cyl(12.05,6.4,'z',0,-65,CP1+2.9,96),box(-12.05,12.05,LB-3,-65,CP1-.1,CP1+6.1),cyl(9.5,60,'z',0,-65,CP1+30,96),cyl(12.05,6.1,'z',0,-65,LT-2.95,96),
      *[cyl(1.25,14,'y',x,LB+6,z,24) for x,z in LV])
def fixed():        # 固定座：夹住转向轴，贴在方管外侧；左右前后通用
    s=add(box(-30,30,-81,-61,218,244),box(-30,30,-101,-61,238.2,244),box(-14,14,-70,-46,216,244),cyl(8.5,3,'z',0,-65,215.5,64))
    return cut(s,cyl(6.1,60,'z',0,-65,230,96),box(-1,1,-65,-40,213,245),*[cyl(2.2,60,'x',0,-53.5,z,24) for z in(221,239)],*[cyl(2.2,60,'y',x,-70,228,24) for x in HA],*[cyl(4.2,40,'y',x,-46,228,24) for x in HA],cyl(2.2,30,'z',0,-91,238,24))
def coup():         # 舵机圆盘和转向轴的连接套
    s=add(cyl(11,CP1-1.2-CP0,'z',0,-65,(CP1-1.2+CP0)/2,96),cyl(8.3,3,'z',0,-65,CP1-1.5,64))
    return cut(s,cyl(6.1,20,'z',0,-65,CP0+15.6,96),*[cyl(1.3,5.4,'z',a,-65+b,CP0+2.6,24) for a,b in((7,0),(-7,0),(0,7),(0,-7))],cyl(2.2,20,'y',0,-75,169,24),box(-3.6,3.6,-74.9,-71.5,165.4,180))
def wmid():         # 中轮：同一个壳，躺成顺着斜梁的方向，直接夹在斜梁上（斜梁坐标，X=斜梁方向）
    s=add(f"({shell()} | rot(0, 90, 0))",box(ZT_-1,POD,LB,F+3,-26.5,26.5),*[xzp([(MC-46,k*24),(MC+52,k*24),(MC+30,k*(MN+16)),(MC-30,k*(MN+16))],-81,-62) for k in(1,-1)],*[box(MC-30,MC+30,-101,-55,*sorted((k*(MN+10.2),k*(MN+16)))) for k in(1,-1)])
    return cut(s,*[f"({c} | rot(0, 90, 0))" for c in shcut()],box(108,125,LB-3,LB+6,-4,4),*[box(MC-15,MC+15,-83,-64,*sorted((k*29,k*(MN+10.3)))) for k in(1,-1)],*[cyl(2.2,60,'y',MC+x,-70,k*MN,24) for x in HA for k in(1,-1)],*[cyl(4.2,30,'y',MC+x,-51,k*MN,24) for x in HA for k in(1,-1)])
PR['wleg']=wleg(); PR['wmid']=wmid()
PR['fixed']=fixed(); PR['coup']=coup()
PR['wlid']=cut(add(box(-26.5,26.5,LB-3,LB-.1,BOT,POD),box(-18,18,LB-.2,F-32.2,-12,GTP-2)),*CH(),*[cyl(1.7,20,'y',x,LB-1,z,24) for x,z in LS])     # 电机舱后盖，六个轮子一样
PR['slid']=cut(add(box(-HW,HW,LB-3,LB-.1,54,184),box(-4,4,LB-.2,-75.4,120,132)),box(-4,4,LB-9,LB+9,170,176),*[cyl(1.7,20,'y',x,LB-1,z,24) for x,z in LV])            # 舵机舱后盖
for k in('mid','cap','plug_l'): PR.pop(k)
MT={'servo2':add(box(-10,10,-75,-35,SVB,SVT),box(-10,10,-82,-28,138.5,141)),'horn2':cyl(10,6,'z',0,-65,SVT+3.3),'shaft2':cyl(6,80,'z',0,-65,203.8),'brg2':cut(add(cyl(12,6,'z',0,-65,CP1+3),cyl(12,6,'z',0,-65,LT-3)),cyl(6,80,'z',0,-65,195)),
    'wmotor':wmotor(),'wshaft':cyl(4,WSH,'y',0,F+4.5+WSH/2,0,48),'wbrg':cut(cyl(8,5,'y',0,F+21.5,0,64),cyl(4,9,'y',0,F+21.5,0,48))}
WM=[('wmotor','steel'),('wshaft','steel'),('wbrg','steel'),('wlid','orange')]
wscr=lambda: [(f'wl{i}',bolt('y',x,0,z,LB-3,-80,10,rs=1.2,nut=0,hh=2),'steel') for i,(x,z) in enumerate(LS)]+[(f'wm{i}',bolt('y',x,0,z,F+6,F-4,10,nut=0),'steel') for i,(x,z) in enumerate(MS)]
# ---------------- 整车各组 ----------------
def wheel_show():
    '''网页和效果图用的轮子：外形大小和碰撞用的一样，花纹和轮辐是示意'''
    n=20;L=[]
    for i in range(n):
        a=i*360/n
        for y,d in((22,0),(-22,9)): L.append(f"(box(9, 40, 12, at=(0, {y}, 80.5)) | rot(0, 0, {14 if y>0 else -14}) | rot(0, {a+d}, 0))")
    tyre=cut(cyl(85,88,'y',0,0,0,80)+' | bevel(outer_rim, 9, segs=3)',cyl(56,100,'y',0,0,0,64),*L)
    sp=[f"(box(11, 7, 40, at=(0, 26, 33)) | rot(0, {i*72}, 0))" for i in range(5)]
    rim=add(cut(cyl(57,80,'y',0,0,0,64),cyl(50,90,'y',0,0,0,64)),cyl(17,9,'y',0,26,0,48),*sp,cut(cyl(51,5,'y',0,5,0,64),cyl(12,20,'y',0,5,0,48)))
    return tyre,rim
SHOW=wheel_show()
def show(P):
    '''把零件表里的光轮子换成好看的轮子'''
    o=[]
    for n,e,m in P:
        if n.endswith('tyre'):
            q=e[len('_tyre'):];o+=[(n,SHOW[0]+q,'rubber'),(n[:-4]+'rim',SHOW[1]+q,'steel')]
        else: o.append((n,e,'teal' if n.startswith('pan') else m))
    return o
def corner_file(): return open(os.path.join(HERE,'..','车轮角','零件.sculta'),encoding='utf8').read()+open(os.path.join(HERE,'..','车轮角','对照件.tail'),encoding='utf8').read()
CM=['flange','adapter','tyre']
UP=[]
STEER=['flange','adapter','tyre','servo','brg']
TOP=[('servo','servo2','black',1),('brg','brg2','steel',1),('horn','horn2','alu',0),('coupler','coup','red',0),('shaft','shaft2','steel',0),('housing','fixed','blue',0)]      # 名字, 模型, 颜色, 是否跟着腿转
def groups(steer=0):
    """返回 {组: [(名字,表达式,材质)]}，左侧；组 bogie / rocker / body"""
    g={'bogie':[],'rocker':[],'body':[]}
    mats=dict(tyre='rubber',motor='steel',flange='steel',shaft='steel',brg='steel',servo='black',horn='alu',bracket='orange',legtop='orange',housing='blue',tower='green',coupler='red',adapter='yellow')
    for grp,x in(('bogie',XF),('rocker',XR)):
        for m in CM:
            e='_'+m+(f' | move(0, 0, {LIFT})' if m in UP else '')
            if steer and m in STEER: e+=f" | move(0, 65, 0) | rot(0, 0, {steer}) | move(0, -65, 0)"
            g[grp].append((f"{'f' if x>0 else 'r'}_{m}",e+f" | move({x}, {YW}, {WR})",mats[m]))
        f='f' if x>0 else 'r';T=(f" | move(0, 65, 0) | rot(0, 0, {steer}) | move(0, -65, 0)" if steer else '')+f" | move({x}, {YW}, {WR})"
        K=' | rot(0, -45, 0)'+('' if x>0 else ' | scale(-1, 1, 1)');K1='' if x>0 else ' | scale(-1, 1, 1)'
        g[grp]+=[(f'{f}_leg','_wleg'+K1+T,'orange')]+[(f'{f}_leg{n}','_'+n+K+T,c) for n,c in WM]+[(f'{f}_leg{n}',e+K+T,c) for n,e,c in wscr()]
        g[grp]+=[(f'{f}_legslid','_slid'+T,'orange')]+[(f'{f}_legsl{i}',bolt('y',a_,0,z_,LB-3,-80,10,rs=1.2,nut=0,hh=2)+T,'steel') for i,(a_,z_) in enumerate(LV)]
        T0=f" | move({x}, {YW}, {WR})"
        g[grp]+=[(f'{f}_{n}','_'+e+(T if q else T0),c) for n,e,c,q in TOP]+[(f'b_hc{f}{z}',bolt('x',0,-53.5,z,14,-14,35)+T0,'steel') for z in(221,239)]
    for m in('flange','adapter','tyre'): g['bogie'].append((f"m_{m}",f"_{m} | move(0, {YW}, {WR})",mats[m]))
    Lr=(SR-23)-(MA+MC-36);Cr=((SR-23)+(MA+MC-36))/2                       # 斜梁长、中点（沿斜梁离关节）
    RL=(PX-23)-(XR-35);RC=((PX-23)+(XR-35))/2                       # 后梁
    N=lambda q:[round(z,1) for z in q];MB=MA+MC
    fr=[SR-a for a in AH]
    P=lambda k,x,z=-JO:bg(f"_{k} | move({x}, 0, {z})")
    g['bogie']+=[('m_mid',f"_wmid | rot(0, -45, 0) | move(0, {YW}, {WR})",'orange'),*[('m_'+n,f"_{n} | rot(0, 45, 0) | move(0, {YW}, {WR})",c) for n,c in WM],*[('m_'+n,f"{e} | rot(0, 45, 0) | move(0, {YW}, {WR})",c) for n,e,c in wscr()],
      ('beam',bg(tube('斜梁','x',round(Lr,1),Cr,0,-JO,2,N([MB+d-Cr for d in HA]+[d-Cr for d in HA]+[a-Cr for a in fr]))),'alu'),('bblock',bg('_bblock'),'blue'),
      ('ftube',tube('前短梁','x',FL,246,YR,PZ,2,HF,(XF-246,)),'alu'),('plug_f',f"_plug_f | move(246, {YR}, {PZ})",'yellow'),
      ('plugm',P('plug_a',MB),'yellow'),('plugb',P('plug_a',0),'yellow'),('plugd',bg(f"_plug_d | scale(-1, 1, 1) | move({SR-51}, 0, {-JO})"),'yellow'),
      ('espacer',ef('_espacer'),'blue'),('ep_o',ef(eplate(AF,1)),'alu'),('ep_i',ef(eplate(AF,-1)),'alu')]
    g['bogie']+=[(f'b_mid{d}',bg(bolt('y',MB+d,0,-JO,25,-10,45)),'steel') for d in HA]+[(f'b_fc{d}',bolt('y',XF+d,0,ZT,YR+25,YR-10,45),'steel') for d in HA]
    g['bogie']+=[('b_vf',bolt('z',XF,YR,0,ZT+16,ZT-10,35),'steel')]+[(f'b_bb{d}',bg(bolt('y',d,0,-JO,-15,15,45)),'steel') for d in HA]
    g['bogie']+=[(f'b_ea{k}',ef(bolt('y',x,0,z,13,-13,35)),'steel') for k,(x,z) in enumerate(eholes(AF))]
    g['rocker']+=[('top',tube('后梁','x',RL,RC,YR,ZT,2,(XR-23-RC,XR+23-RC,PX-AR[1]-RC,PX-AR[0]-RC),(XR-RC,)),'alu'),('down',el(arm(tube('下折臂','x',56,51,0,0,2,[a-51 for a in AH]))),'alu'),
      ('plug_rr',f"_plug_a | move({XR}, {YR}, {ZT})",'yellow'),('plug_rf',f"_plug_r | move({PX-61.2}, {YR}, {ZT})",'yellow'),('plug_dn',el(arm("_plug_d | move(51, 0, 0)")),'yellow'),
      ('rp_o',el(eplate(AR,1)),'alu'),('rp_i',el(eplate(AR,-1)),'alu'),('pclamp',el('_pclamp'),'green'),
      ('fork_out',bg('_fork_out'),'orange'),('fork_in',bg('_fork_in'),'orange'),('jshaft',cyl(6,52,'y',BX,YR,BZ),'steel'),
      *[(f'stop{k}',bg(cut(cyl(4,31.8,'y',x,0,STZ),cyl(2.2,40,'y',x,0,STZ,24))),'red') for k,x in enumerate((-48,48))],('tube',cut(cyl(15,100,'y',PX,107,PZ),cyl(12,120,'y',PX,107,PZ)),'steel')]
    g['rocker']+=[(f'b_rc{d}',bolt('y',XR+d,0,ZT,YR+25,YR-10,45),'steel') for d in HA]+[('b_rv',bolt('z',XR,YR,0,ZT+16,ZT-10,35),'steel'),('b_pin',el(bolt('x',0,0,35,15,-15,45)),'steel')]
    g['rocker']+=[(f'b_ra{k}',el(bolt('y',x,0,z,*((19.8,-19.8,45) if k in(3,4) else (13,-13,35)))),'steel') for k,(x,z) in enumerate(eholes(AR))]
    g['rocker']+=[(f'b_st{x}',bg(bolt('y',x,0,STZ,19.8,-19.8,45)),'steel') for x in(48,-48)]
    x0,x1=BC-BL/2,BC+BL/2
    b=g['body']
    for s,t in((1,'l'),(-1,'r')):
        zx=(x0+14,PX-45,PX+37,x1-14);yb=(x0+6,x1-6);yt=(x0+6,DX-29,DX+21,x1-6)
        b.append((f'bl_{t}',btube('车身下长梁','x',BL,BC,s*102,Z0+10,2,[('z',x-BC,-1) for x in zx]+[('y',x-BC,s) for x in yb]),'alu'))
        b.append((f'tl_{t}',btube('车身上长梁','x',BL,BC,s*102,Z1-10,2,[('z',x-BC,1) for x in zx]+[('y',x-BC,s) for x in yt]),'alu'))
        zm=(Z0+Z1)/2;bh=[('x',PZ-2-zm,0),('x',PZ-23-zm,0)];yh=[('y',282-zm,s)]
        for k,(x,nm,H,q) in enumerate(((x0+10,'车身角立柱',yh,4),(PX-41,'车身中立柱',bh+yh,4),(PX+41,'车身中立柱',bh+yh,4),(x1-10,'车身角立柱',yh,4))):
            b.append((f'v{k}_{t}',btube(nm,'z',115,x,s*102,zm,q,H),'alu'));E='_j_e';f=-1 if k==0 else 1
            b.append((f'je{k}t_{t}',f"{E} | rot({f*90}, 0, 0) | rot(0, -90, 0) | move({x}, {s*102}, {Z1-20})",'yellow'))
            b.append((f'je{k}b_{t}',f"{E} | rot({-f*90}, 0, 0) | rot(0, 90, 0) | move({x}, {s*102}, {Z0+20})",'yellow'))
            if k in(1,2): b.append((f'jm{k}_{t}',f"_j_k | rot(0, -90, 0) | move({x}, {s*102}, 286)",'yellow'))
        b.append((f'jt3_{t}',f"_j_k | rot(0, -90, 0) | move({x1-10}, {s*102}, 286)",'yellow'))
        for z,Y,o in((Z0+10,yb,-1),(Z1-10,yt,1)):
            b+=[(f'jk{a}{o}_{t}',f"_j_k | rot(0, 0, {90-a*90}) | move({x0+10 if a>0 else x1-10}, {s*102}, {z})",'yellow') for a in(1,-1)]
            b+=[(f'jtz{x}{o}_{t}',f"_j_k | move({x-4}, {s*102}, {z})",'yellow') for x in zx[1:3]]+[(f'jty{x}{o}_{t}',f"_j_k | rot(0, 0, {a}) | move({x+b_}, {s*102}, {z})",'yellow') for x,a,b_ in zip(Y[1:-1],(0,180),(4,-4))]
            b+=[(f'bz{x}{o}_{t}',bolt('z',x,s*102,0,z+o*5.6,z-o*18.2,35,nut=3.2,rn=3.6),'steel') for x in zx]
            b+=[(f'by{x}{o}_{t}',bolt('y',x,0,z,s*107.6,s*83.8,35,nut=3.2,rn=3.6),'steel') for x in Y]
        b+=[(f'bc{x}_{t}',bolt('y',x,0,282,s*107.6,s*83.8,35,nut=3.2,rn=3.6),'steel') for x in(31,145)]
        b+=[(f'bbr{a}{dz}_{t}',bolt('x',0,s*102,PZ+dz,PX+a*51,PX+a*31,35,rs=1.65,nut=0),'steel') for a in(1,-1) for dz in(-2,-23)]
        b.append((f'bearing_{t}','_bearing'+(' | scale(1, -1, 1)' if s<0 else ''),'blue'))
    for k,(x,z) in enumerate(((x0+10,Z0+10),(x1-10,Z0+10),(x0+10,Z1-10),(x1-10,Z1-10),(DX-25,Z1-10),(DX+25,Z1-10),(31,278),(145,278))):
        sy=(33,-33) if k in(4,5) else (36,-36) if k==3 else (62,-62) if k in(6,7) else ()
        nm={3:'相机横梁',4:'平衡杆座横梁',5:'平衡杆座横梁',6:'电脑横梁',7:'电脑横梁'}.get(k,'车身普通横梁')
        b.append((f'c{k}',btube(nm,'y',184,x,0,z,{0:3,3:1,4:2,6:2}.get(k),[('z',y,'R') for y in sy]),'alu'))
        for s in(1,-1):
            f=1 if (k in(0,2,4,5))==(s>0) else -1
            b.append((f'jc{k}{s}',f"_j_e | rot({90 if k>5 else 0 if f>0 else 180}, 0, 0) | rot(0, 0, {s*90}) | move({x}, {s*92}, {z})",'yellow'))
        for y in sy:
            b.append((f'rn{k}{y}',rivnut(x,y,z+10),'steel'))
            hd={3:366,4:366,5:366,6:292,7:293}[k];b.append((f'bs{k}{y}',bolt('z',x,y,0,hd-(1.6 if k<6 else 0),z,10,nut=0),'steel'))
    b+=[('dbase','_dbase','blue'),('dshaft',cyl(6,38,'z',DX,0,380),'steel'),('camera','_cam','orange')]
    btube('平衡杆','y',280,DX,0,DZ,1,BARH)
    b+=[('nuc',box(16,133,-56,56,292.2,343),'black'),('batt',box(BTX-26,BTX+26,-78,78,208.4,246),'red'),('batt_tray','_batt_tray','blue'),('pc_plate','_pc_plate','green')]
    pb=lambda X0,X1,Y0,Y1,z0,z1: box(BX0+X0,BX0+X1,11-Y1,11-Y0,z0,z1)
    b+=[('board',add(pb(0,220,0,100,BZB,BZB+1.6),pb(80,140,-78,1,BZB,BZB+1.6)),'green'),('brain',pb(15,115,0,100,BZB+31.6,BZB+33.2),'green'),('pi',pb(20,105,20,76,BZB+43,BZB+62),'red')]
    b+=[('rc1',pb(157,206,56,99,BZB-27,BZB-.1),'red'),('rc2',pb(142.7,191.4,56.6,98.8,BZB+1.7,BZB+28.7),'red'),('rc3',pb(168.5,217.3,13.7,55.9,BZB+1.7,BZB+28.7),'red')]
    b+=[(f'post{k}',f"_post_long | move({x}, {y}, 0)",'blue') for k,(x,y) in enumerate(POST)]+[(f'postb{k}',f"_post_short | move({x}, {y}, 0)",'blue') for k,(x,y) in enumerate(POSTB)]
    # 面板（查碰撞和出图用；切割图在 面板.py）
    hole=lambda s: cut(box(x0,x1,*((112.1,114) if s>0 else (-114,-112.1)),Z0,Z1),cyl(18,20,'y',PX,s*113,PZ,96))
    b+=[('pan_l',hole(1),'alu'),('pan_r',hole(-1),'alu'),('pan_f',box(x1+.1,x1+2,-114,114,Z0,Z1),'alu'),('pan_b',box(x0-2,x0-.1,-114,114,Z0,Z1),'alu'),('pan_bot',box(x0,x1,-112,112,Z0-3,Z0-.1),'alu'),
      ('pan_t1',cut(box(x0,19,-112,112,Z1+.1,Z1+2),box(DX-35,DX+35,-43,43,Z1-1,Z1+5)),'alu'),('pan_t2',cut(box(21,x1,-112,112,Z1+.1,Z1+2),box(CAMX-11,x1+1,-46,46,Z1-1,Z1+5)),'alu')]
    return g
import math
LY=130; ARM=EYE-PZ; LINK=PX-DX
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
    out+=[('dtop','_dtop'+R_,'red'),('bar',btube('','y',280,DX,0,DZ,None,BARH)+R_,'alu')]
    out+=[(f'bar_s{q}',f"_j_k | rot(0, 0, {90 if q<0 else -90}) | move({DX}, {q+(-4 if q<0 else 4)}, {DZ})"+R_,'yellow') for q in(130,-130)]+[(f'bar_p{q}',f"_j_k | rot(0, 0, {90 if q<0 else -90}) | move({DX}, {q+(4 if q<0 else -4)}, {DZ})"+R_,'yellow') for q in(32,-32)]
    out+=[(f'bar_b{q}',bolt('x',0,q,DZ,DX-18,DX+18,45)+R_,'steel') for q in(32,-32)]
    for s,a in((1,roc),(-1,ar)):
        r_=math.radians(y);B=(DX-s*LY*math.sin(r_),s*LY*math.cos(r_),EYE);ex,ez=eye(a);A=(ex,s*LY,ez);d=[A[i]-B[i] for i in range(3)];L=math.hypot(*d)
        pit=-math.degrees(math.asin(d[2]/L));yaw=math.degrees(math.atan2(d[1],d[0]))
        out+=[(f'rod{s}',f"{cyl(4,L-16,'x',L/2,0,0)} | rot(0, {pit}, 0) | rot(0, 0, {yaw}) | move({B[0]}, {B[1]}, {B[2]})",'steel'),(f'eb{s}',cyl(8,7,'z',*B),'steel'),(f'ea{s}',cyl(8,6.9,'y',*A),'steel')]
    return out
MAT=dict(rubber='(0.14,0.14,0.15)',steel='(0.7,0.73,0.76)',alu='(0.77,0.79,0.81)',black='(0.12,0.14,0.17)',orange='(0.23,0.26,0.3)',blue='(0.12,0.31,0.55)',green='(0.12,0.31,0.55)',red='(0.88,0.39,0.12)',yellow='(0.56,0.59,0.62)',teal='(0.17,0.65,0.61)')
def header():
    return corner_file()+'\n'+'\n'.join(f"_{k} = {v}" for k,v in [*PR.items(),*MT.items()])+'\n'
