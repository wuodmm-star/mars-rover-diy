"""火星车整车模型：唯一的尺寸来源。生成 sculta 模型、切割清单、板子图。
坐标：X 向前，Y 向左，Z 向上，地面 z=0，中轮轴 x=0。单位毫米。"""
import re,os
HERE=os.path.dirname(os.path.abspath(__file__))
WR=85; YW=236; YR=145; YS=171          # 轮半径 / 轮中心 / 悬挂型材 / 转向轴 离车中线
XF,XR=260,-300                         # 前、后转向轴
ZB=WR+104                              # 低处型材中心高 189
BX,BZ=130,217                          # 前中轮摇臂关节
ZT=280                                 # 上梁中心高
PX,PZ=-10,313                          # 主转轴
BL,BW=330,224; BC=-10                  # 车身长宽、中心 x
Z0,Z1=205,360                          # 车身底、顶
DX=-110; DZ=414; EYE=428.5             # 平衡杆：中心高 / 球头高
def box(x0,x1,y0,y1,z0,z1): return f"box({x1-x0}, {y1-y0}, {z1-z0}, at=({(x0+x1)/2}, {(y0+y1)/2}, {(z0+z1)/2}))"
def cyl(r,h,axis,x,y,z,segs=64): return f"cyl({r}, {h}, axis={axis}, segs={segs}, at=({x}, {y}, {z}))"
def add(*a): return a[0]+''.join(f" | add({b})" for b in a[1:])
def cut(a,*b): return a+''.join(f" | cut({c})" for c in b)
CUTS=[]                                # 型材: (名称, 长, 每车数量)
def rail(name,axis,L,cx,cy,cz,n=None):
    if n and (name,L,n) not in CUTS: CUTS.append((name,L,n))
    d={'x':(L,20,20),'y':(20,L,20),'z':(20,20,L)}[axis]
    return f"box({d[0]}, {d[1]}, {d[2]}, at=({cx}, {cy}, {cz}))"

# ---- 铝方管：悬挂 20x20x1.5（TW），车身 20x20x1（BW_）：横穿孔(沿 Y)和竖穿孔(沿 Z)都按离管子中点的距离写 ----
TW=1.5; BW_=1.0; TUBES=[]                       # (名称, 长, 每车数量, 横穿孔, 竖穿孔)
def tube(name,axis,L,cx,cy,cz,n,hy,hz=()):
    if n and not any(t[0]==name for t in TUBES): TUBES.append((name,L,n,tuple(hy),tuple(hz)))
    i=20-2*TW;d={'x':(L,20,20),'z':(20,20,L)}[axis];q={'x':(L+2,i,i),'z':(i,i,L+2)}[axis]
    p=lambda o:(cx+o,cz) if axis=='x' else (cx,cz+o)
    return cut(f"box({d[0]}, {d[1]}, {d[2]}, at=({cx}, {cy}, {cz}))",f"box({q[0]}, {q[1]}, {q[2]}, at=({cx}, {cy}, {cz}))",
      *[cyl(2.2,30,'y',p(o)[0],cy,p(o)[1],24) for o in hy],*[cyl(2.2,30,'z',cx+o,cy,cz,24) for o in hz])
BT=[]                                  # 车身管: (名称, 长, 每车数量, [(孔方向, 离中点, 大孔在哪面)])
def btube(name,axis,L,cx,cy,cz,n=None,H=()):
    '''H: (孔方向, 沿管偏移, 大孔面 +1/-1/0 无, 另一方向偏移)；大孔 9 毫米让螺丝头沉进管里'''
    if n and not any(t[0]==name for t in BT): BT.append((name,L,n,tuple(H)))
    k='xyz'.index(axis);c=[cx,cy,cz];C=[]
    sz=lambda a,b:tuple(a if i==k else b for i in range(3))
    for d,o,big,*q in H:
        p=list(c);p[k]+=o;j='xyz'.index(d)
        if q: p[3-k-j]+=q[0]
        C.append(cyl(2.2,30,d,*p,24))
        if big: p[j]+=big*9.5;C.append(cyl(4.5,2,d,*p,24))
    return cut(f"box({', '.join(map(str,sz(L,20)))}, at=({cx}, {cy}, {cz}))",f"box({', '.join(map(str,sz(L+2,20-2*BW_)))}, at=({cx}, {cy}, {cz}))",*C)
def bolt(axis,x,y,z,h,n,ln,rs=2,nut=5,rn=4,hh=4):           # M4：h=头下平面 n=螺母贴合面 ln=螺丝长；x/y/z 里沿轴那个不用
    s=1 if h>n else -1;c=lambda r,a,b:cyl(r,abs(a-b),axis,*{'x':((a+b)/2,y,z),'y':(x,(a+b)/2,z),'z':(x,y,(a+b)/2)}[axis],24)
    return add(c(rs,h,h-s*ln),c(3.5,h,h+s*hh),*([c(rn,n,n-s*nut)] if nut else []))
HA=(23,-23)                            # 每个夹紧处统一：横穿 ±23，竖穿 0
HD=(-55,-30,16,55); HDZ=(-7,)          # 后段长撑块
STZ=BZ+2.8                             # 限位螺栓高：前中梁转到约 20 度时顶住
BX0=-169; BZB=238                      # 官方电机板：左后角 x、板底高
brd=lambda X,Y:(BX0+X,11-Y)            # 官方板坐标 -> 车身坐标
POST=[brd(*q) for q in((216,4),(216,96),(125,-74),(90,-74))]; POSTB=[brd(*q) for q in((4,4),(4,96))]
# ---------------- 打印件 ----------------
PR={}
# 中轮支架：套住电机，直接夹在型材侧面和顶面（轮子坐标系同车轮角）
def mid():
    s=add(cyl(24,30,'y',0,-39,0,96),box(-24,24,-80,-50,-24,24),box(-22,22,-81,-55,20,120),box(-30,30,-101,-55,114.2,120),box(-30,30,-81,-66,94,120))
    return cut(s,cyl(19,80,'y',0,-69,0,96),cyl(11.2,20,'y',0,-24,0,96),*[cyl(1.7,20,'y',a,-24,b,24) for a in(9.9,-9.9) for b in(9.9,-9.9)],
      *[cyl(2.2,60,'y',x,-70,104,24) for x in(23,-23)],*[cyl(4.2,30,'y',x,-51,104,24) for x in(23,-23)],cyl(2.2,30,'z',0,-91,115,24))
PR['mid']=mid()
# 关节轴承座：坐在前中梁上，两个 6901 轴承，轴沿 Y
def bblock():
    s=add(box(BX-34,BX+34,YR-13,YR+13,199.2,206),cyl(18,26,'y',BX,YR,BZ,96),box(BX-18,BX+18,YR-13,YR+13,199.2,BZ),box(BX-34,BX+34,YR+10.2,YR+15,180,206),box(BX-34,BX+34,YR-15,YR-10.2,180,206))
    return cut(s,cyl(12.05,6.1,'y',BX,YR+10,BZ,96),cyl(12.05,6.1,'y',BX,YR-10,BZ,96),cyl(9.5,40,'y',BX,YR,BZ,96),
      *[cyl(2.2,60,'y',BX+d,YR,ZB,24) for d in HA])
PR['bblock']=bblock()
# 关节侧板：两片夹住上梁，下端挂关节轴
def fork(s):
    a,b=(YR+16,YR+24) if s>0 else (YR-24,YR-16)
    i,j=(YR+10.2,YR+17) if s>0 else (YR-17,YR-10.2)
    r=add(box(BX-55,BX+20,a,b,BZ,290),cyl(20,8,'y',BX,(a+b)/2,BZ,96),box(BX-55,BX+20,i,j,268,292),box(BX-55,BX-41,a,b,STZ-7,BZ+12),box(BX,BX+55,a,b,STZ-7,STZ+14))
    return cut(r,*[cyl(2.2,60,'y',BX+d*48,YR+s*20,STZ,24) for d in(1,-1)],cyl(6.1,60,'y',BX,YR+s*20,BZ,96),*[cyl(2.2,60,'y',BX+d,YR+s*20,ZT,24) for d in(6,-40)],*[cyl(5.6,8.4,'y',BX+x,YR+s*24,z,32) for x,z in((6,ZT),(-40,ZT),(48,STZ),(-48,STZ))],box(BX-34,BX-10,a-1,b+1,BZ+30,ZT-20),
      box(BX-1,BX+1,a-1,b+1,BZ-30,BZ),cyl(2.2,60,'x',BX,(a+b)/2,BZ-13,24))
PR['fork_out']=fork(1); PR['fork_in']=fork(-1)
# 管内撑块：防止螺丝把方管夹扁
PW=20-2*TW-.4
PR['plug_a']=cut(box(-35,35,-PW/2,PW/2,-PW/2,PW/2),*[cyl(2.2,30,'y',o,0,0,24) for o in HA],cyl(2.2,30,'z',0,0,0,24))
PR['plug_d']=cut(box(-65,65,-PW/2,PW/2,-PW/2,PW/2),*[cyl(2.2,30,'y',o,0,0,24) for o in HD],*[cyl(2.2,30,'z',o,0,0,24) for o in HDZ])
# 车身管内接头（长轴沿 X）。K 角上；T 梁中；M 中立柱；E 管端藏螺母；S 普通撑块
h_=(20-2*BW_-.4)/2;rec=lambda d,o:[cyl(2.2,30,d,o,0,0,24)]+[cyl(4.2,6.4,d,o,*((s*h_,0) if d=='y' else (0,s*h_)),24) for s in(1,-1)]
bx=lambda a,b:box(a,b,-h_,h_,-h_,h_)
PR['j_k']=cut(bx(-9.5,18),*rec('y',-4),*rec('z',4))
PR['j_t']=cut(bx(-8,8),*rec('z',0))
PR['j_m']=cut(bx(-20,20),cyl(2.2,30,'z',8,0,0,24),*rec('y',-9))
def jend(o): return cut(bx(-26,0),*[box(-27,-13.5,-9,9,*((4.8,9) if s>0 else (-9,-4.8))) for s in(1,-1)],cyl(2.2,40,'x',-10,o,0,24),box(-11.7,-8.2,o-3.65,o+3.65,-4.1,h_+1),cyl(1.7 if o else 2.2,30,'y',-20,0,0,24))
PR['j_e4']=jend(4);PR['j_e0']=jend(0)
PR['j_s']=cut(bx(-7,7),cyl(2.2,30,'z',0,0,0,24))
PR['j_s4']=cut(bx(-7,7),cyl(2.2,30,'y',0,0,-4,24))
# 后架铝板 3 毫米：内侧一整片，外侧两条
RX=XR+7; PZC=234.5
RIN_H=[(RX+o,z) for o in HD for z in(ZB,ZT)]+[(RX+o,PZC+d) for o in(-55,55) for d in HA]
def rplate():
    return cut(box(RX-65,RX+65,YR-13,YR-10,ZB-10,ZT+10),box(RX-39,RX+39,YR-15,YR-8,ZB+14,ZT-14),*[cyl(2.2,10,'y',x,YR-11.5,z,24) for x,z in RIN_H])
def rstrip(s):
    a,b=sorted((RX+s*65,RX+s*39));return cut(box(a,b,YR+10,YR+13,ZB-10,ZT+10),*[cyl(2.2,10,'y',RX+s*55,YR+11.5,z,24) for z in(ZB,ZT,PZC+23,PZC-23)])
# 主转轴夹座：夹在上梁顶面，抱住 30 管，上面伸出平衡杆拉臂
def pclamp():
    s=add(box(PX-40,PX+40,YR-10,YR+10,290.2,297),box(PX-24,PX+24,YR-10,YR+10,290.2,PZ+24),box(PX-15,PX+15,YR-10,YR+10,PZ,EYE+9),box(PX-40,PX+40,YR+10.2,YR+15,270,297),box(PX-40,PX+40,YR-15,YR-10.2,270,297))
    return cut(s,cyl(15.1,60,'y',PX,YR,PZ,96),box(PX+10,PX+30,YR-12,YR+12,PZ-1.5,PZ+1.5),cyl(2.2,60,'z',PX+20,YR,PZ,24),cyl(4.2,8,'z',PX+20,YR,PZ+24,24),
      *[cyl(2.2,60,'y',PX+d,YR,ZT,24) for d in HA],cyl(2.2,60,'y',PX,YR,EYE,24))
PR['pclamp']=pclamp()
# 车身轴承座：夹在两根立柱之间，两个 6806
def bearing():
    s=box(PX-31,PX+31,62,112,PZ-27,PZ+27)
    return cut(s,cyl(21.05,7.1,'y',PX,108.5,PZ,96),cyl(21.05,7.1,'y',PX,65.5,PZ,96),cyl(18,60,'y',PX,87,PZ,96),
      *[cyl(1.7,14,'x',PX+a*26,102,PZ+b,24) for a in(1,-1) for b in(7,-18)])
PR['bearing']=bearing()
# 平衡杆转座：底座坐在两根顶横梁上，两个 6901；上件夹住杆
def dbase():
    s=add(box(DX-35,DX+35,-25,25,360.2,366),cyl(17,19.6,'z',DX,0,360.2+9.8,96))
    return cut(s,cyl(12.05,6.1,'z',DX,0,376.8,96),cyl(12.05,6.1,'z',DX,0,363.2,96),cyl(9.5,40,'z',DX,0,370,96),*[cyl(2.2,40,'z',DX+a*25,b*17,363,24) for a in(1,-1) for b in(1,-1)])
PR['dbase']=dbase()
PR['dtop']=cut(add(box(DX-18,DX+18,-22,22,380.6,404),box(DX-18,DX+18,-40,40,396,404),box(DX-18,DX-10.2,-40,40,396,415),box(DX+10.2,DX+18,-40,40,396,415)),cyl(6.1,19.6,'z',DX,0,389.5,96),
  box(DX+4,DX+30,-1,1,380,395.5),cyl(2.2,60,'y',DX+12.5,0,388,24),*[cyl(2.2,60,'x',DX,b*32,DZ-5+1,24) for b in(1,-1)])
# 相机架：左右各偏 35 度，装在车顶前横梁
CAMX=BC+BL/2-10
def cam():
    s=add(box(CAMX-10,CAMX+10,-45,45,360.2,366),box(CAMX-6,CAMX+6,-12,12,360.2,400))
    p=lambda t:f"box(5, 100, 30, at=(26, 0, 0)) | rot(0, 0, {t}) | move({CAMX-14}, {(1 if t>0 else -1)*46}, 402)"
    return s,p
s,p=cam()
PR['cam']=add(s,box(CAMX-6,CAMX+6,-60,60,388,400),f"({p(35)})",f"({p(-35)})")+''.join(f" | cut({cyl(2.2,30,'z',CAMX,b,363,24)})" for b in(36,-36))

# 电池座：放在底板上，两条绑带从两侧长孔穿过；内 56×162，电池小就垫泡棉
BTX=94
PR['batt_tray']=cut(box(BTX-31,BTX+31,-84,84,205.2,232),box(BTX-28,BTX+28,-81,81,208.2,240),*[box(BTX-40,BTX+40,s*45-12,s*45+12,212,240) for s in(1,-1)],
  *[cyl(2.2,20,'z',BTX,s*68,206,24) for s in(1,-1)],*[cyl(4.2,3,'z',BTX,s*68,208.7,24) for s in(1,-1)],box(BTX-15,BTX+15,-90,-70,214,240))
# 电脑托板：架在两根横梁上
PR['pc_plate']=cut(add(box(14,155,-62,62,288.2,292),box(12.5,15.5,-62,62,288.2,298),box(133.5,136.5,-62,62,288.2,298)),
  *[cyl(2.2,20,'z',x,y,290,24) for x in(31,145) for y in(50,-50)],*[cyl(4.2,5,'z',31,y,292,24) for y in(50,-50)],*[box(50+i*15,57+i*15,-40,40,280,300) for i in range(4)],*[box(35,115,s*59.5-1.5,s*59.5+1.5,280,300) for s in(1,-1)])
# 电路板支柱：长的站底板，短的站后横梁，M3 自攻
PR['post_long']=cut(cyl(4,32.6,'z',0,0,205.2+16.3,48),cyl(1.25,60,'z',0,0,220,24))
PR['post_short']=cut(cyl(4,12.6,'z',0,0,225.2+6.3,48),cyl(2.2,8,'z',0,0,227,24),cyl(1.25,20,'z',0,0,235,24))
# 电机防尘罩：套在电机尾巴上，扎带勒紧，下面出线
PR['cap']=cut(cyl(21,55,'y',0,-114,0,96),cyl(18.95,53,'y',0,-113,0,96),box(-4,4,-141,-127,-25,-12),box(-1,1,-105,-80,10,25),cut(cyl(22,4,'y',0,-95,0,96),cyl(20.2,5,'y',0,-95,0,96)))
# ---------------- 整车各组 ----------------
def corner_file(): return open(os.path.join(HERE,'..','车轮角','零件.sculta'),encoding='utf8').read()+open(os.path.join(HERE,'..','车轮角','对照件.tail'),encoding='utf8').read()
CM=['bracket','motor','flange','adapter','shaft','coupler','horn','brg','housing','tower','servo','tyre']
STEER=['bracket','motor','flange','adapter','shaft','coupler','horn','tyre']
def groups(steer=0):
    """返回 {组: [(名字,表达式,材质)]}，左侧；组 bogie / rocker / body"""
    g={'bogie':[],'rocker':[],'body':[]}
    mats=dict(tyre='rubber',motor='steel',flange='steel',shaft='steel',brg='steel',servo='black',horn='alu',bracket='orange',housing='blue',tower='green',coupler='red',adapter='yellow')
    for grp,x in(('bogie',XF),('rocker',XR)):
        for m in CM:
            e='_'+m
            if steer and m in STEER: e+=f" | move(0, 65, 0) | rot(0, 0, {steer}) | move(0, -65, 0)"
            if m=='motor': g[grp].append((f"{'f' if x>0 else 'r'}_cap",'_cap'+e[len('_motor'):]+f" | move({x}, {YW}, {WR})",'black'))
            g[grp].append((f"{'f' if x>0 else 'r'}_{m}",e+f" | move({x}, {YW}, {WR})",mats[m]))
    for m in('motor','flange','adapter','tyre'): g['bogie'].append((f"m_{m}",f"_{m} | move(0, {YW}, {WR})",mats[m]))
    g['bogie']+= [('m_mid',f"_mid | move(0, {YW}, {WR})",'orange'),('m_cap',f"_cap | move(0, {YW}, {WR})",'black'),
      ('beam',tube('前中梁','x',350,135,YR,ZB,2,(-158,-112,-28,18,102,148),(-135,125)),'alu'),('bblock','_bblock','blue')]
    g['rocker']+=[('top',tube('上梁','x',508,-104,YR,ZT,2,(-244,-219,-173,-134,71,117,194,240)),'alu'),('low',tube('后轮短梁','x',130,RX,YR,ZB,2,HD,HDZ),'alu'),
      ('post1',tube('后轮立柱','z',71,XR-48,YR,PZC,4,HA),'alu'),('post2',tube('后轮立柱','z',71,XR+62,YR,PZC,4,HA),'alu'),
      ('fork_out','_fork_out','green'),('fork_in','_fork_in','green'),('jshaft',cyl(6,52,'y',BX,YR,BZ),'steel'),
      ('pclamp','_pclamp','green'),*[(f'stop{k}',cut(cyl(4,31.8,'y',x,YR,STZ),cyl(2.2,40,'y',x,YR,STZ,24)),'red') for k,x in enumerate((BX-48,BX+48))],('tube',cut(cyl(15,100,'y',PX,107,PZ),cyl(12,120,'y',PX,107,PZ)),'steel')]
    P=lambda x,z:f"_plug_a | move({x}, {YR}, {z})"
    g['bogie']+=[(f'plug{k}',P(x,ZB),'yellow') for k,x in enumerate((0,BX,XF))]
    g['bogie']+=[(f'b_mid{d}',bolt('y',d,0,ZB,YR+25,YR-10,45),'steel') for d in HA]+[(f'b_fc{d}',bolt('y',XF+d,0,ZB,YR+25,YR-10,45),'steel') for d in HA]
    g['bogie']+=[(f'b_v{x}',bolt('z',x,YR,0,WR+120,ZB-10,35),'steel') for x in(0,XF)]+[(f'b_bb{d}',bolt('y',BX+d,0,ZB,YR-15,YR+15,40),'steel') for d in HA]
    g['rocker']+=[('plug_pc',P(PX,ZT),'yellow'),('plug_fk',P(BX-17,ZT),'yellow')]+[(f'plug_p{k}',f"_plug_a | rot(0, 90, 0) | move({RX+o}, {YR}, {PZC})",'yellow') for k,o in enumerate((-55,55))]
    g['rocker']+=[(f'plug_d{k}',f"_plug_d | move({RX}, {YR}, {z})",'yellow') for k,z in enumerate((ZB,ZT))]
    g['rocker']+=[('rplate',rplate(),'alu'),('rs1',rstrip(-1),'alu'),('rs2',rstrip(1),'alu'),('b_rv',bolt('z',XR,YR,0,WR+120,ZB-10,35),'steel')]
    g['rocker']+=[(f'b_rc{d}',bolt('y',XR+d,0,ZB,YR+25,YR-13,45),'steel') for d in HA]+[(f'b_rt{o}',bolt('y',RX+o,0,ZT,YR+10,YR-13,30),'steel') for o in HD[1:3]]
    g['rocker']+=[(f'b_rp{o}_{k}',bolt('y',RX+o,0,z,YR-13,YR+13,35),'steel') for o in(-55,55) for k,z in enumerate((ZB,ZT,PZC+23,PZC-23))]
    g['rocker']+=[(f'b_pc{d}',bolt('y',PX+d,0,ZT,YR-15,YR+15,40),'steel') for d in HA]+[(f'b_fk{x}',bolt('y',BX+x,0,ZT,YR-19.8,YR+19.8,45),'steel') for x in(6,-40)]
    g['rocker']+=[(f'b_st{x}',bolt('y',BX+x,0,STZ,YR-19.8,YR+19.8,45),'steel') for x in(48,-48)]
    x0,x1=BC-BL/2,BC+BL/2
    b=g['body']
    for s,t in((1,'l'),(-1,'r')):
        zx=(x0+14,PX-41,PX+41,x1-14);yb=(x0+6,-25,x1-6);yt=(x0+6,DX-25,DX+25,x1-6)
        b.append((f'bl_{t}',btube('车身下长梁','x',BL,BC,s*102,Z0+10,2,[('z',x-BC,-1) for x in zx]+[('y',x-BC,s) for x in yb]),'alu'))
        b.append((f'tl_{t}',btube('车身上长梁','x',BL,BC,s*102,Z1-10,2,[('z',x-BC,1) for x in zx]+[('y',x-BC,s) for x in yt]),'alu'))
        zm=(Z0+Z1)/2;bh=[('x',PZ+7-zm,0),('x',PZ-18-zm,0)];yh=[('y',278-zm,s)]
        for k,(x,nm,H,q) in enumerate(((x0+10,'车身后立柱',[],2),(PX-41,'车身中后立柱',bh,2),(PX+41,'车身中前立柱',bh+yh,2),(x1-10,'车身前立柱',yh,2))):
            b.append((f'v{k}_{t}',btube(nm,'z',115,x,s*102,zm,q,H),'alu'));E='_j_e4' if k in(0,3) else '_j_e0';f=-1 if k==0 else 1
            b.append((f'je{k}t_{t}',f"{E} | rot({f*90}, 0, 0) | rot(0, -90, 0) | move({x}, {s*102}, {Z1-20})",'yellow'))
            b.append((f'je{k}b_{t}',f"{E} | rot({-f*90}, 0, 0) | rot(0, 90, 0) | move({x}, {s*102}, {Z0+20})",'yellow'))
            if k in(1,2): b.append((f'jm{k}_{t}',f"_j_m | rot(0, -90, 0) | move({x}, {s*102}, 287)",'yellow'))
        b.append((f'jt3_{t}',f"_j_t | rot(90, 0, 0) | rot(0, 90, 0) | move({x1-10}, {s*102}, 278)",'yellow'))
        for z,Y,o in((Z0+10,yb,-1),(Z1-10,yt,1)):
            b+=[(f'jk{a}{o}_{t}',f"_j_k | rot(0, 0, {90-a*90}) | move({x0+10 if a>0 else x1-10}, {s*102}, {z})",'yellow') for a in(1,-1)]
            b+=[(f'jtz{x}{o}_{t}',f"_j_t | move({x}, {s*102}, {z})",'yellow') for x in zx[1:3]]+[(f'jty{x}{o}_{t}',f"_j_t | rot(90, 0, 0) | move({x}, {s*102}, {z})",'yellow') for x in Y[1:-1]]
            b+=[(f'bz{x}{o}_{t}',bolt('z',x,s*102,0,z+o*5.6,z-o*18.2,30,nut=3.2,rn=3.6),'steel') for x in zx]
            b+=[(f'by{x}{o}_{t}',bolt('y',x,0,z,s*107.6,s*83.8,30,nut=3.2,rn=3.6),'steel') for x in Y]
        b+=[(f'bc{x}_{t}',bolt('y',x,0,278,s*107.6,s*83.8,30,nut=3.2,rn=3.6),'steel') for x in(31,145)]
        b+=[(f'bbr{a}{dz}_{t}',bolt('x',0,s*102,PZ+dz,PX+a*51,PX+a*31,30,rs=1.65,nut=0),'steel') for a in(1,-1) for dz in(7,-18)]
        b.append((f'bearing_{t}','_bearing'+(' | scale(1, -1, 1)' if s<0 else ''),'blue'))
    for k,(x,z) in enumerate(((x0+10,Z0+10),(x1-10,Z0+10),(-25,Z0+10),(x0+10,Z1-10),(x1-10,Z1-10),(DX-25,Z1-10),(DX+25,Z1-10),(31,278),(145,278))):
        sy=(17,-17) if k in(5,6) else (36,-36) if k==4 else (50,-50) if k in(7,8) else ()
        nm={0:'车身普通横梁',1:'车身普通横梁',2:'车身普通横梁',3:'车身普通横梁',4:'相机横梁',5:'平衡杆座横梁',6:'平衡杆座横梁',7:'电脑横梁',8:'电脑横梁'}[k]
        b.append((f'c{k}',btube(nm,'y',184,x,0,z,{0:4,4:1,5:2,7:2}.get(k),[('z',y,0) for y in sy]),'alu'))
        for s in(1,-1):
            f=1 if (k in(0,3))==(s>0) else -1
            b.append((f'jc{k}{s}',f"{'_j_e4' if k in(0,1,3,4) else '_j_e0'} | rot({0 if f>0 else 180}, 0, 0) | rot(0, 0, {s*90}) | move({x}, {s*92}, {z})",'yellow'))
        for y in sy:
            b.append((f'js{k}{y}',f"_j_s | rot(0, 0, 90) | move({x}, {y}, {z})",'yellow'))
            hd={4:366,5:366,6:366,7:289.5,8:292}[k];b.append((f'bs{k}{y}',bolt('z',x,y,0,hd,z-10,35 if k<7 else 30,hh=2.4 if k==7 else 4),'steel'))
    b+=[('dbase','_dbase','blue'),('dshaft',cyl(6,38,'z',DX,0,380),'steel'),('camera','_cam','orange')]
    btube('平衡杆','y',280,DX,0,DZ,1,BARH)
    b+=[('nuc',box(16,133,-56,56,292.2,343),'black'),('batt',box(BTX-26,BTX+26,-78,78,208.4,246),'red'),('batt_tray','_batt_tray','blue'),('pc_plate','_pc_plate','green')]
    pb=lambda X0,X1,Y0,Y1,z0,z1: box(BX0+X0,BX0+X1,11-Y1,11-Y0,z0,z1)
    b+=[('board',add(pb(0,220,0,100,BZB,BZB+1.6),pb(80,140,-78,1,BZB,BZB+1.6)),'green'),('brain',pb(15,115,0,100,BZB+31.6,BZB+33.2),'green'),('pi',pb(20,105,20,76,BZB+43,BZB+62),'red')]
    b+=[('rc1',pb(157,206,56,99,BZB-27,BZB-.1),'red'),('rc2',pb(142.7,191.4,56.6,98.8,BZB+1.7,BZB+28.7),'red'),('rc3',pb(168.5,217.3,13.7,55.9,BZB+1.7,BZB+28.7),'red')]
    b+=[(f'post{k}',f"_post_long | move({x}, {y}, 0)",'blue') for k,(x,y) in enumerate(POST)]+[(f'postb{k}',f"_post_short | move({x}, {y}, 0)",'blue') for k,(x,y) in enumerate(POSTB)]
    # 面板（查碰撞和出图用；切割图在 面板.py）
    hole=lambda s: cut(box(x0,x1,*((112.1,115) if s>0 else (-115,-112.1)),Z0,Z1),cyl(18,20,'y',PX,s*113,PZ,96))
    b+=[('pan_l',hole(1),'alu'),('pan_r',hole(-1),'alu'),('pan_f',box(x1+.1,x1+3,-115,115,Z0,Z1),'alu'),('pan_b',box(x0-3,x0-.1,-115,115,Z0,Z1),'alu'),('pan_bot',box(x0,x1,-112,112,Z0-3,Z0-.1),'alu'),
      ('pan_t1',cut(box(x0,19,-112,112,Z1+.1,Z1+3),box(DX-36,DX+36,-26,26,Z1-1,Z1+5)),'alu'),('pan_t2',cut(box(21,x1,-112,112,Z1+.1,Z1+3),box(CAMX-11,x1+1,-46,46,Z1-1,Z1+5)),'alu')]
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
BARH=[('z',130,0),('z',-130,0),('x',32,0,-4),('x',-32,0,-4)]
def linkage(roc):
    y,ar=diff(roc);out=[];R_=f" | move({-DX}, 0, 0) | rot(0, 0, {y}) | move({DX}, 0, 0)"
    out+=[('dtop','_dtop'+R_,'red'),('bar',btube('','y',280,DX,0,DZ,None,BARH)+R_,'alu')]
    out+=[(f'bar_s{q}',f"_j_s | rot(0, 0, 90) | move({DX}, {q}, {DZ})"+R_,'yellow') for q in(130,-130)]+[(f'bar_p{q}',f"_j_s4 | rot(0, 0, 90) | move({DX}, {q}, {DZ})"+R_,'yellow') for q in(32,-32)]
    out+=[(f'bar_b{q}',bolt('x',0,q,DZ-4,DX-18,DX+18,45)+R_,'steel') for q in(32,-32)]
    for s,a in((1,roc),(-1,ar)):
        r_=math.radians(y);B=(DX-s*LY*math.sin(r_),s*LY*math.cos(r_),EYE);ex,ez=eye(a);A=(ex,s*LY,ez);d=[A[i]-B[i] for i in range(3)];L=math.hypot(*d)
        pit=-math.degrees(math.asin(d[2]/L));yaw=math.degrees(math.atan2(d[1],d[0]))
        out+=[(f'rod{s}',f"{cyl(4,L-16,'x',L/2,0,0)} | rot(0, {pit}, 0) | rot(0, 0, {yaw}) | move({B[0]}, {B[1]}, {B[2]})",'steel'),(f'eb{s}',cyl(8,7,'z',*B),'steel'),(f'ea{s}',cyl(8,6.9,'y',*A),'steel')]
    return out
MAT=dict(rubber='(0.16,0.16,0.17)',steel='(0.6,0.62,0.66)',alu='(0.78,0.8,0.82)',black='(0.22,0.24,0.3)',orange='(0.93,0.45,0.12)',blue='(0.16,0.45,0.8)',green='(0.2,0.62,0.4)',red='(0.8,0.2,0.25)',yellow='(0.95,0.78,0.2)')
def header():
    return corner_file()+'\n'+'\n'.join(f"_{k} = {v}" for k,v in PR.items())+'\n'
