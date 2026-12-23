"""大车每个零件一件（带真孔、带螺丝）+ 拆解时怎么走。build(b) 里的 b 就是 大车.py
P=(编号, 种类, 模型, 颜色, 组, 1=左右各一/0=只有一件, [(开始,结束,(dx,dy,dz)),...])，时间单位=步"""
import math
def build(b):
    g=globals();[g.__setitem__(k,getattr(b,k)) for k in dir(b) if not k.startswith('__')]
    P=[];r2=R2
    def A(k,e,c,grp,side=1,mv=(),n=''): P.append((f'{k}{len(P)}',k,e,c,grp,side,list(mv)))
    # ---- 小东西
    hexr=lambda d:.94*d
    def by(pts,y,s,L,d):                # 沿 y 的螺丝：y=头下平面，s=+1 头朝外；pts=(x,z)
        return add(*[add(cyl(d/2,L,'y',x,y-s*L/2,z,20),cyl(hexr(d),.65*d,'y',x,y+s*.325*d,z,6)) for x,z in pts])
    ny=lambda pts,y,s,d: add(*[cut(cyl(hexr(d),.8*d,'y',x,y-s*.4*d,z,6),cyl(d/2+.25,2*d,'y',x,y,z,20)) for x,z in pts])      # 螺母：y=贴合面，在它的 -s 侧
    def bz(pts,z,s,L,d): return add(*[add(cyl(d/2,L,'z',x,y,z-s*L/2,20),cyl(hexr(d),.65*d,'z',x,y,z+s*.325*d,6)) for x,y in pts])
    def bx(pts,x,s,L,d): return add(*[add(cyl(d/2,L,'x',x-s*L/2,y,z,20),cyl(hexr(d),.65*d,'x',x+s*.325*d,y,z,6)) for y,z in pts])
    nx=lambda pts,x,s,d: add(*[cut(cyl(hexr(d),.8*d,'x',x-s*.4*d,y,z,6),cyl(d/2+.25,2*d,'x',x,y,z,20)) for y,z in pts])
    hy=lambda pts,d,y=0:[cyl(d/2,300,'y',x,y,z,20) for x,z in pts]
    def fl(P_,h,rr,bore,e,d): return cut(ucfl(P_,h,rr),cyl(bore/2+.12,200,'z',0,0,0,64),*[cyl(d/2,60,'z',x,0,0,20) for x in(e/2,-e/2)])
    ring=lambda R_,r_,w,ax,*c: cut(cyl(R_,w,ax,*c,48),cyl(r_+.12,w+4,ax,*c,48))
    XZ=lambda H_,d:[(x,z) for x,z,q in H_ if abs(q-d)<.1]
    M=lambda e,*t:f"({e} | move({', '.join(map(str,t))}))"
    # ---- 时间表（每一步见 STEPS）
    W0,LEGD,BOG,ROC,EXP,EX2=0,2,4.4,5,9,9.55
    bog=(BOG,5,(200,0,-200));roc=(ROC,6,(0,430,0))
    e1=lambda dy:(EXP,EX2,(0,dy,0));e2=lambda *v:(EX2,10,v)
    # ---- 轮子
    h=W/2
    for w,x,y,base in(('f',XF,YW,[bog]),('m',0,YWM,[bog]),('r',XR,YW,[roc])):
        S='bogie' if w=='m' else 'steer_'+w;m0=[(W0,1,(0,310,0))]+base
        A('tyre',at(TY,x,y,R),'rubber',S,1,m0+[(EXP,EX2,(0,120,0)),e2(0,150,0)]);A('rim',at(RI,x,y,R),'steel',S,1,m0+[(EXP,EX2,(0,120,0))])
        A('hub',at(HU,x,y,R),'black',S,1,m0);A('lug',at(LUG,x,y,R),'steel',S,1,m0+[(EXP,EX2,(0,190,0)),e2(0,180,0)])
    # ---- 四个转向头和腿
    for w,x,m,PL,PH,base,par in(('f',XF,1,FP,FPH,[bog],'bogie'),('r',XR,-1,RP,RPH,[roc],'rocker')):
        T=lambda e:f"({e} | scale({m}, 1, 1) | move({x}, {YR}, {PZ}))";TS=lambda e:f"({e} | scale({m}, 1, 1) | move({x}, {YS}, {PZ}))"
        c8=[(a,z) for a in(22.5,-22.5) for z in(-25,-165)];up=[(a,-25) for a in(22.5,-22.5)];dn=[(a,-165) for a in(22.5,-22.5)];u12=XZ(HCH,13)
        A('col',T(cut(add(prof('z',CT-CB,-22.5,0,(CT+CB)/2),prof('z',CT-CB,22.5,0,(CT+CB)/2)),*hy(c8,9))),'alu',par,1,base+[e2(0,0,-130)])
        nm='fplate' if w=='f' else 'rplate'
        A(nm,T(plate(PL,PH,22.5,30.5)),'steel',par,1,base+[e1(70)]);A(nm,T(plate(PL,PH,-30.5,-22.5)),'steel',par,1,base+[e1(-60)])
        bh=[(a,z) for a,z in XZ(PH,9) if (round(a,1),z) not in [(round(p,1),q) for p,q in c8]]
        A('b8L',T(add(by(bh,30.5,1,70,8),by(dn,30.5,1,70,8))),'steel',par,1,base+[e1(210)]);A('n8',T(ny(bh+dn,-30.5,1,8)),'steel',par,1,base+[e1(-105)])
        seatm=[(1.4,2,(0,0,170))]+base
        A('b8L',T(by(up,-30.5,-1,74,8)),'steel',par,1,[(1,1.4,(0,-85,0))]+base+[e1(-90)]);A('n8',T(ny(up,34.5,-1,8)),'steel',par,1,seatm)      # 电机座的两颗从里侧穿，外侧有联轴器挡着
        A('seat',T(seat()),'steel',par,1,seatm)
        mot=cut(add(cyl(36,42,'z',0,O,ZM+31,48),*[cyl(8,14,'z',a,O+c,ZM+7,20) for a,c in M6],cyl(31,104,'x',-88,O+35,ZM+35,48)+" | bevel(outer_rim, 6, segs=2)",cyl(14,60,'x',-12,O+35,ZM+35,32),cyl(5,48,'z',0,O,ZM-12,24)),*[cyl(3.15,20,'z',a,O+c,ZM,20) for a,c in M6])
        A('smotor',T(mot),'blue',par,1,seatm+[e1(0),e2(0,0,80)]);A('b6',T(bz([(a,O+c) for a,c in M6],ZM-4,-1,13,6)),'steel',par,1,seatm+[e2(0,0,-60)])
        for z in(ZU,ZL): A('ucp',T(cut(ucp(z),cyl(15.12,80,'z',0,O,z,64),*hy([(60.5,z),(-60.5,z)],13))),'blue',par,1,base+[e1(140)])
        A('b12',T(by(u12,46,1,37,12)),'steel',par,1,base+[e1(230)]);A('n12',T(ny(u12,22.5,1,12)),'steel',par,1,base+[e1(15)])
        A('coup',TS(cut(cyl(27.5,78,'z',0,0,-45,48),cyl(15.12,40,'z',0,0,-68,48),cyl(5.12,40,'z',0,0,-16,32))),'red',par,1,base+[e1(115)])
        # 跟着转的一套
        S='steer_'+w;lm=[(LEGD,3,(0,0,-250))]+base;dn2=(EXP,EX2,(0,0,-150))
        ax=[(LX,R-PZ+z) for _,z,_2 in AXH];sb=[(0,z) for z in(-278,-310,-364)];s4=[(y,z) for y in(32,-32) for z in(-254,-334)]
        A('shaft30',TS(cyl(15,-50-SB,'z',0,0,(SB-50)/2,40)),'steel',S,1,lm)
        for z in(-254,-334): A('sk',TS(cut(sk(z),cyl(15.12,60,'z',0,0,z,64),*[cyl(5.4,60,'x',SKX+6,y,z,20) for y in(32,-32)])),'blue',S,1,lm+[dn2,e2(75*m,0,0)])
        A('b10s',TS(bx(s4,SKX+12,1,30,10)),'steel',S,1,lm+[dn2,e2(150*m,0,0)]);A('n10',TS(nx(s4,SKX-8,1,10)),'steel',S,1,lm+[dn2,e2(-20*m,0,0)])
        A('skp',TS(cut(box(SKX-8,SKX,-45,45,-378,-240),*[cyl(d/2,30,'x',SKX-4,y,z,20) for y,z,d in SKH])),'steel',S,1,lm+[dn2,e2(25*m,0,0)])
        A('b8s',TS(bx(sb,SKX,1,65,8)),'steel',S,1,lm+[dn2,e2(115*m,0,0)]);A('n8',TS(nx(sb,LX-22.5,1,8)),'steel',S,1,lm+[dn2,e2(-45*m,0,0)])
        A('leg',TS(cut(prof('z',LT-(R-25-PZ),LX,0,(LT+R-25-PZ)/2),*hy(ax,9),*[cyl(4.5,80,'x',LX,y,z,20) for y,z in sb])),'alu',S,1,lm+[dn2])
        for yy,dy in(((22.5,30.5),45),((-30.5,-22.5),-40)): A('axp',TS(M(cut(plate(AXP,AXH,*yy),*KEYH(*yy)),0,0,R-PZ)),'steel',S,1,lm+[dn2,e2(0,dy,0)])
        A('b8L',TS(by(ax,30.5,1,70,8)),'steel',S,1,lm+[dn2,e2(0,140,0)]);A('n8',TS(ny(ax,-30.5,1,8)),'steel',S,1,lm+[dn2,e2(0,-75,0)])
        A('col25',TS(ring(22,12.5,15,'y',0,4,R-PZ)),'blue',S,1,lm+[dn2])
    # ---- 主摇臂（原点=主转轴）
    T=lambda e:M(e,PX,YR,PZ);K='rocker';o=[roc];ra=[(x,z) for x,z,d in ARMH[:4]];h8=XZ(ARMH,15);h6=[TJ(x,0) for x in(58.5,-58.5)];pins=[TJ(x,4) for x in(88,-88)]
    rb=[(XR-PX+q,z) for q in(145,80) for z in(22.5,-22.5)];xa,xb=XR+45-PX,-62
    A('beamr',T(cut(p80('x',xb-xa,(xa+xb)/2,0,0),*hy(ra+rb,9))),'alu',K,1,o)
    for yy,dy in(((G,G+8),70),((-G-8,-G),-60)): A('arm',T(plate(ARM,ARMH,*yy)),'steel',K,1,o+[e1(dy)])
    A('lever',T(plate(LEV,LEVH,-G,-G+8)),'blue',K,1,o+[e1(-35)])
    for s,dy in((1,30),(-1,-25)): A('wash',T(add(*[ring(8,4,6.3,'y',x,s*(22.5+3.2),z) for x,z in ra])),'steel',K,1,o+[e1(dy)])
    A('b8L',T(by(ra,G+8,1,84,8)),'steel',K,1,o+[e1(230)]);A('n8',T(ny(ra,-G-8,1,8)),'steel',K,1,o+[e1(-105)])
    u8=fl((87.5,50),51,30,40,144,15);u6=fl((74,40),40,25,30,117,13)
    A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(-90, 0, 0) | scale(1, 1, -1) | move(0, {G+8}, 0))"),'blue',K,1,o+[e1(150)]);A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(90, 0, 0) | move(0, {-G-8}, 0))"),'blue',K,1,o+[e1(-120)])
    A('b14',T(by(h8,G+22,1,38,14)),'steel',K,1,o+[e1(225)]);A('n14',T(ny(h8,G,1,14)),'steel',K,1,o+[e1(28)])
    A('b14',T(by(h8,-G-22,-1,44,14)),'steel',K,1,o+[e1(-185)]);A('n14',T(ny(h8,-G+8,-1,14)),'steel',K,1,o+[e1(-3)])
    J=lambda e:bg(e)
    for s,dy in((1,125),(-1,-110)): A('ucfl206',J(f"(({u6}) | rot({-90*s}, 0, 0) | move(0, {s*(G+8)}, 0))"),'blue',K,1,o+[e1(dy)])
    f6=[(58.5,0),(-58.5,0)]
    A('b12',J(by(f6,G+22,1,35,12)),'steel',K,1,o+[e1(190)]);A('n12',J(ny(f6,G,1,12)),'steel',K,1,o+[e1(28)])
    A('b12',J(by(f6,-G-22,-1,35,12)),'steel',K,1,o+[e1(-165)]);A('n12',J(ny(f6,-G,-1,12)),'steel',K,1,o+[e1(-28)])
    A('pin',J(add(*[ring(8,4,2*G-.4,'y',x,0,4) for x in(88,-88)])),'steel',K,1,o)
    A('b8L',J(by([(88,4),(-88,4)],G+8,1,84,8)),'steel',K,1,o+[e1(230)]);A('n8',J(ny([(88,4),(-88,4)],-G-8,1,8)),'steel',K,1,o+[e1(-105)])
    A('shaft30',cyl(15,2*(G+8+42),'y',BX,YR,BZ,40),'steel',K,1,[(4,4.4,(0,240,0)),roc])
    # ---- 前中摇臂（关节坐标，X 顺着斜梁）
    K='bogie';o=[bog];hi=SR-10;Xe=((EX-BX)+(PZ-BZ))*r2;zb=-JO
    sd=XZ(SADH,9);fh=[(Xe-u,zb+q) for u in(40,125) for q in(22.5,-22.5)];mh=[(MA+q,zb+c) for q in(44,96) for c in(22.5,-22.5)];sk2=[(32,0),(-32,0)]
    A('beamb',J(cut(p80('x',hi-LO,(LO+hi)/2,0,zb),*hy(sd+fh+mh,9),*[cyl(5.4,24,'z',x,0,45+zb,20) for x in(32,-32)])),'alu',K,1,o)
    for yy,dy in(((22.5,27.5),60),((-27.5,-22.5),-50)): A('sad',J(plate(SAD,SADH,*yy)),'steel',K,1,o+[e1(dy)])
    A('b8L',J(by(sd,27.5,1,64,8)),'steel',K,1,o+[e1(150)]);A('n8',J(ny(sd,-27.5,1,8)),'steel',K,1,o+[e1(-90)])
    q=60*r2;A('sk',J(cut(add(box(-42,42,-14,14,45-JO,57-JO),box(-24,24,-14,14,45-JO,18)),cyl(15.12,60,'y',0,0,0,64),*[cyl(5.4,60,'z',x,0,50-JO,20) for x in(32,-32)])),'blue',K,1,o+[e2(-q,0,q)])
    A('b10s',J(bz(sk2,57-JO,1,21,10)),'steel',K,1,o+[e2(-2.2*q,0,2.2*q)])
    F=lambda e:f"(({e}) | rot(0, 45, 0) | move(0, {YR}, {R}))";mz=XZ(MXH,9)
    for yy,dy in(((22.5,30.5),50),((-30.5,-22.5),-45)): A('mxp',F(cut(plate(MXP,MXH,*yy),*KEYH(*yy))),'steel',K,1,o+[e1(dy)])
    A('b8L',F(by(mz,30.5,1,70,8)),'steel',K,1,o+[e1(145)]);A('n8',F(ny(mz,-30.5,1,8)),'steel',K,1,o+[e1(-85)]);A('col25',F(ring(22,12.5,15,'y',0,4,0)),'blue',K,1,o)
    # ---- 车身
    K='body';h=15;zt=(8,9,(0,0,110));zd=(8,9,(0,0,-110))
    def br(pl,x,y,z,a,c):
        L,t=28,5;e=[(0,0),(L*a,0),(L*a,t*c),(t*a,L*c),(0,L*c)];e=e if a*c>0 else e[::-1];s=f"extrude2d([{', '.join(map(str,e))}], -12.5, 12.5)"
        return f"(({s}){dict(xy='',xz=' | rot(90, 0, 0)',yz=' | rot(90, 0, 0) | rot(0, 0, 90)')[pl]} | move({x}, {y}, {z}))"
    yb=BW-h
    for z,mv in((Z0+h,zd),(Z1-h,zt)): A('railx',prof('x',X1-X0,(X0+X1)/2,yb,z,30),'alu',K,1,[mv])
    for x,d in((X0+h,1),(PX-65,-1),(PX+65,1),(X1-h,-1)):
        A('post',prof('z',Z1-Z0-60,x,yb,(Z0+Z1)/2,30),'alu',K,1);A('brk',add(br('xz',x+d*15.05,yb,Z0+30.05,d,1),br('xz',x+d*15.05,yb,Z1-30.05,d,-1)),'steel',K,1,[(9,10,(d*22,0,0))])
    crs=[(X0+h,Z0+h,zd),(X1-h,Z0+h,zd),(X0+h,Z1-h,zt),(X1-h,Z1-h,zt),(PX,Z0+h,zd),(DX-49.5,Z1-h,zt),(DX+49.5,Z1-h,zt)]
    for i,(x,z,mv) in enumerate(crs):
        A('raily',prof('y',2*BW-60,x,0,z,30),'alu',K,0,[mv]);yi=BW-30.05
        A('brk',br('xy',x+15.05,yi,z,1,-1) if i>3 else br('yz',x,yi,z+(15.05 if z<600 else -15.05),-1,1 if z<600 else -1),'steel',K,1,[mv,(9,10,(0,-25,0))])
    A('plt',M(plate(PLT,PLH,BW,BW+8),PX,0,PZ),'steel',K,1,[(6,7,(0,75,0))]);A('b6',M(by(XZ(PLH,7),BW+8,1,15,6),PX,0,PZ),'steel',K,1,[(6,7,(0,120,0))])
    A('col40',ring(29,20,16,'y',PX,BW-38,PZ),'blue',K,1)
    A('shaft40',cut(cyl(20,2*(YR+G+59),'y',PX,0,PZ,48),cyl(12,2*(YR+G+65),'y',PX,0,PZ,40)),'steel',K,0)
    A('batt',box(95,205,-138,138,Z0+34,Z0+160),'red',K,0,[(7,8,(400,0,0))]);A('pc',box(-66,30,-90,90,Z0+34,Z0+90),'black',K,0,[(7,8,(365,0,0))]);A('drv',box(-290,-110,-140,140,Z0+34,Z0+60),'pcb',K,0,[(7,8,(-330,0,0))])
    bpt=[(DX+49.5,0),(DX-49.5,0)]
    A('ucfl205',M(fl((66,36),32,24,25,99,13),DX,0,Z1+4),'blue',K,0,[(3.3,4,(0,0,330)),zt]);A('b8s',bz(bpt,Z1+18,1,25,8),'steel',K,0,[(3.3,4,(0,0,400)),zt])
    cx=X1-40;cm=(3.3,4,(0,0,330));A('campost',xzp([(cx-34,Z1+4),(cx+34,Z1+4),(cx+20,Z1+115),(cx-20,Z1+115)],-26,26),'orange',K,0,[cm,zt])
    for t in(35,-35):
        f=lambda e:f"(({e}) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, {Z1+143}))"
        A('cam',f(box(5,31,-85,85,-28,28)),'orange',K,0,[cm,zt,(9,10,(0,0,60))]);A('lens',f(add(*[cyl(15,8,'x',35.1,d,0,40) for d in(50,-50)])),'black',K,0,[cm,zt,(9,10,(0,0,60))])
    # 面板
    K='pan';c=3
    A('pans',cut(box(X0,X1,BW,BW+c,Z0,Z1),box(PX-84,PX+84,BW-20,BW+20,PZ-107,PZ+72)),'teal',K,1,[(6,7,(0,50,0))])
    A('panf',box(X1,X1+c,-BW-c,BW+c,Z0,Z1),'teal',K,0,[(6,7,(460,0,0))]);A('panb',box(X0-c,X0,-BW-c,BW+c,Z0,Z1),'teal',K,0,[(6,7,(-430,0,0))])
    A('pant',cut(box(X0-c,X1+c,-BW-c,BW+c,Z1,Z1+4),*[cyl(4.5,20,'z',x,y,Z1,20) for x,y in bpt]),'teal',K,0,[(3.3,4,(0,0,230)),zt]);A('pand',box(X0,X1,-BW,BW,Z0-4,Z0),'teal',K,0,[(6,7,(0,0,-90)),zd])
    # ---- 平衡杆
    K='bar';up=[(3.3,4,(0,0,470)),zt]
    A('bar',prof('y',2*LY+30,DX,0,DZ,30),'alu',K,0,up+[(9,10,(0,0,40))]);A('shaft25',cyl(12.5,55,'z',DX,0,DZ-43.5,32),'steel',K,0,up+[(9,10,(0,0,-45))])
    A('shf',M(cut(add(cyl(35,8,'z',0,0,-19,40),cyl(20,20,'z',0,0,-29,40)),cyl(12.62,80,'z',0,0,-30,48),*[cyl(3.4,30,'z',0,y,-19,20) for y in(28,-28)]),DX,0,DZ),'red',K,0,up)
    A('b6',bz([(DX,28),(DX,-28)],DZ-23,-1,14,6),'steel',K,0,up+[(9,10,(0,0,-50))])
    # 拉杆（布局页里由网页自己画，组名 rod）
    K='rod';zr=EYE;ru=[(3.3,4,(0,0,600)),zt];ly=LY
    A('rod',cut(add(cyl(5,PX-DX-20,'x',(PX+DX)/2,ly,zr,24),cyl(13,14,'z',DX,ly,zr,32),cyl(13,14,'y',PX,ly,zr,32)),cyl(4.2,30,'z',DX,ly,zr,24),cyl(5.2,30,'y',PX,ly,zr,24)),'steel',K,1,ru)
    A('b10e',by([(PX,zr)],ly+7,1,40,10),'steel',K,1,[(3,3.3,(0,75,0)),*ru]);A('n10',ny([(PX,zr)],YR-G,1,10),'steel',K,1,[(3,3.3,(0,-45,0)),*ru])
    A('spc',ring(8,4,7.6,'z',DX,ly,DZ+19),'steel',K,1,[(3.3,4,(0,0,535)),zt]);A('b8s',bz([(DX,ly)],zr+7,1,29,8),'steel',K,1,[(3,3.3,(0,0,50)),*ru])
    return P
STEPS=['把车架起来，松开轮子轴上的轴环，六个轮子往外抽','从里侧抽出电机座的两颗螺丝，转向电机往上提','松开联轴器和轴承上的顶丝，腿连着转向轴往下抽','拆车顶：先松拉杆两头的螺丝，再把拉杆、平衡杆、相机、顶板往上拿','抽出关节轴，前面的斜梁往前下方拿开','整个主摇臂从大钢轴上往外滑出来','拆四面的板子和主转轴座板','电池和电脑从车头拿出来，驱动器从车尾拿出来','松开角码，上下梁分开','每一组再拆成单个零件：先抽螺丝，再分开板子']
