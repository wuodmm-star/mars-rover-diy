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
    EXP,EX2=8,8.5
    bog=(5.4,6,(200,0,-200));roc=(6,7,(0,430,0))
    e1=lambda dy:(EXP,EX2,(0,dy,0));e2=lambda *v:(EX2,9,v)
    # ---- 轮子
    h=W/2
    for w,x,y,base in(('f',XF,YW,[bog]),('m',0,YWM,[bog]),('r',XR,YW,[roc])):
        S='bogie' if w=='m' else 'steer_'+w;m0=[(0,1,(0,310,0))]+base
        A('tyre',at(TY,x,y,R),'rubber',S,1,m0+[(EXP,EX2,(0,120,0)),e2(0,150,0)]);A('rim',at(RI,x,y,R),'steel',S,1,m0+[(EXP,EX2,(0,120,0))])
        A('hub',at(HU,x,y,R),'black',S,1,m0);A('lug',at(LUG,x,y,R),'steel',S,1,m0+[(EXP,EX2,(0,190,0)),e2(0,180,0)])
    # ---- 四个转向头和腿：直折 U 形板 + 独立平板电机座(3030角码可调同轴度) + 推力轴承 51106 + 梁内钢衬套 + 内背板 + 双出轴顶部编码器
    for w,x,m,BH,base,par in(('f',XF,1,FBH,[bog],'bogie'),('r',XR,-1,RBH,[roc],'rocker')):
        T=lambda e:f"({e} | scale({m}, 1, 1) | move({x}, {YR}, {PZ}))";TS=lambda e:f"({e} | scale({m}, 1, 1) | move({x}, {YS}, {PZ}))"
        S='steer_'+w;md=[(1.4,2,(0,210,0))]+base
        A('head',T(plate(HEAD,HEADH,22.5,UY)),'steel',par,1,md)
        A('slv',T(add(*[ring(10,5.15,44.6,'y',a,0,z) for a,z in BH])),'steel',par,1,base)
        A('b10h',T(by(BH,-26.5,-1,65,10)),'steel',par,1,[(1,1.3,(0,-110,0))]+base)
        A('wash',T(add(*[ring(18,5.2,4,'y',a,-24.5,z) for a,z in BH])),'steel',par,1,[(1,1.3,(0,-40,0))]+base)
        A('b14s',T(by(B14,22.5,-1,33,14)),'steel',par,1,md+[e1(-75)])
        up1=lambda dz:md+[(7.4,7.65,(0,0,dz))]
        A('seat',T(seat()),'orange',par,1,up1(115))
        A('b5',T(by(STW,UY+9,1,20,5)),'steel',par,1,md+[(7.1,7.3,(0,70,0))])
        # GW6280 按卖家的图：三个凸脚朝下，电机中心比脚底高 35、离输出轴 35，直径 62，全长 176
        mot=cut(add(cyl(36,35,'z',0,O,ZM+29.5,48),cyl(13,14,'z',0,O,ZM+9,32),*[cyl(9,14,'z',a,O+c,ZM+7,20) for a,c in M6],*[f"(box(0, 25.4, -2.5, 2.5, 4, 13) | rot(0, 0, {q}) | move(0, {O}, {ZM}))".replace('box(0, 25.4, -2.5, 2.5, 4, 13)',box(0,25.4,-2.5,2.5,4,13)) for q in(-90,30,150)],cyl(31,100,'x',-82,MY,ZM+35,48)+" | bevel(outer_rim, 5, segs=2)",cyl(14,60,'x',-12,MY,ZM+35,32),cyl(8,12,'x',-134,MY,ZM+35,24),cyl(5,40,'z',0,O,ZM-16,24)),*[cyl(3.15,20,'z',a,O+c,ZM,20) for a,c in M6])
        A('smotor',T(mot),'blue',par,1,up1(190));A('b6',T(bz([(a,O+c) for a,c in M6],UZ1+8,-1,16,6)),'steel',par,1,up1(75))
        # 电机盖子：照着电机外形放大一圈的薄壳（离电机 2、壳厚 2.5），一头一尾各一颗 M5，松开就能直着往上提
        def skin(o,z0): return [cyl(36+o,47+o-z0,'z',0,O,ZM+(47+o+z0)/2,56),cyl(31+o,108+2*o,'x',-86,MY,ZM+35,56),box(-140-o,-32+o,MY-31-o,MY+31+o,ZM+z0,ZM+35),cyl(14+o,54+o,'x',(o-36)/2+9,MY,ZM+35,40),box(-36,18+o,MY-14-o,O,ZM+z0,ZM+35)]
        cap=add(cut(add(*skin(4.5,0),*[cyl(6.5,3,'z',a,c,ZM+1.5,24) for a,c in CPH],box(28,48,O-10.5,O+2.5,ZM,ZM+3),box(-151.5,-138,MY-6.5,MY+6.5,ZM,ZM+3)),*skin(2,-20),*[cyl(2.7,20,'z',a,c,ZM,16) for a,c in CPH]))
        cm=[(7.15,7.4,(0,0,330))]
        A('mcap',T(cap),'alu',par,1,md+cm);A('b5',T(bz(CPH,ZM+3,1,10,5)),'steel',par,1,md+[(7,7.15,(0,0,20)),*cm])
        for z in(ZU,ZL): A('ucp',T(cut(ucp(z),cyl(15.12,80,'z',0,O,z,64),*[cyl(7.1,18,'y',x,UY+9,z,24) for x in(33,-33)])),'blue',par,1,md+[(8.5,9,(0,130,0))])
        A('coup',TS(cut(cyl(27.5,78,'z',0,0,5,48),cyl(15.12,40,'z',0,0,-16,48),cyl(5.12,60,'z',0,0,34,32))),'red',S,1,md+[(7.65,8,(0,120,0))])
        A('mag',TS(add(*[f"({cyl(5,3,'y',0,-29,MAGZ,24)} | rot(0, 0, {q}))" for q in(-MAGA,0,MAGA)])),'black',S,1,md+[(7.65,8,(0,120,0))])
        A('hall',T(add(box(-10,10,UY+3.2,UY+4.8,-32,-12),box(-3,3,UY+2.2,UY+3.3,-23,-17))),'pcb',par,1,up1(115)+[(8.5,9,(0,0,-40))])
        lm=md+[(7,7.5,(0,0,-250))];dn2=(EXP,EX2,(0,0,-190));az_=R-PZ
        A('shaft30',TS(cut(cyl(15,ST-SB,'z',0,0,(SB+ST)/2,40),cyl(5.15,60,'x',0,0,PINZ,20))),'steel',S,1,lm)
        A('leg',TS(cut(box(-20,20,-20,20,LB,LT),box(-15.05,15.05,-15.05,15.05,LB-9,LT+9),*[box(min(a*NOTCH,a*30),max(a*NOTCH,a*30),min(c*NOTCH,c*30),max(c*NOTCH,c*30),LT-5,LT+5) for a in(1,-1) for c in(1,-1)],cyl(4,20,'x',20,0,PZT,20),cyl(4,20,'y',0,-20,PZT,20),cyl(5.15,60,'x',0,0,PINZ,20),*KEYH2(az_))),'alu',S,1,lm+[dn2])
        A('b10c',TS(bx([(0,PINZ)],20,1,60,10)),'steel',S,1,lm+[(7.6,7.95,(110*m,0,0)),dn2]);A('n10',TS(nx([(0,PINZ)],-20,1,10)),'steel',S,1,lm+[(7.6,7.95,(-60*m,0,0)),dn2])
        A('b8g',TS(add(cyl(4,8,'x',19,0,PZT,16),cyl(4,8,'y',0,-19,PZT,16))),'steel',S,1,lm+[dn2])
        A('col25',TS(ring(COL,AX/2,16,'y',0,-28.5,az_)),'blue',S,1,lm+[dn2,(8.5,9,(0,-70,0))])      # 轮轴里端的 25 对开轴环
    # ---- 主摇臂（原点=主转轴）
    T=lambda e:M(e,PX,YR,PZ);K='rocker';o=[roc];ra=XZ(ARMH,11);h8=B8;f6=[(58.5,0),(-58.5,0)];J=lambda e:bg(e)
    rb=[(XR-PX-x,z) for x,z in RBH];xa,xb=XR-85-PX,-62
    A('beamr',T(cut(p80('x',xb-xa,(xa+xb)/2,0,0),*hy(ra+rb,21))),'alu',K,1,o)
    for q in(box(-565-PX,-168-PX,-5,5,-44.7,-43),box(-430-PX,-168-PX,-5,5,43,44.7)): A('slotcap',T(q),'black',K,1,o)      # 封槽条，盖住槽里的线
    A('endcap',T(add(box(xa-4,xa,-22.5,22.5,-45,45),box(xa-.1,xa+10,-19.8,19.8,-11.8,11.8))),'black',K,1,o+[(EXP,EX2,(-90,0,0))])      # 塑料端盖，堵住空腔
    A('slv',T(add(*[ring(10,5.15,44.6,'y',x,0,z) for x,z in ra])),'steel',K,1,o)
    A('arm',T(plate(ARM,ARMH,G,G+8)),'steel',K,1,o+[e1(70)]);A('armi',T(plate(ARMI,ARMIH,-G-8,-G)),'steel',K,1,o+[e1(-60)])
    for s,dy in((1,30),(-1,-25)): A('armp',T(plate(ARMP,ARMPH,s*22.5 if s>0 else -G,G if s>0 else -22.5)),'steel',K,1,o+[e1(dy)])      # 8mm 整块铝垫板取代 4 片平垫
    A('b10L',T(by(ra,G+8,1,90,10)),'steel',K,1,o+[e1(230)]);A('n10',T(ny(ra,-G-8,1,10)),'steel',K,1,o+[e1(-105)])
    u8=fl((87.5,50),51,30,40,144,16);u6=fl((74,40),40,25,30,117,16)
    A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(-90, 0, 0) | scale(1, 1, -1) | move(0, {G+8}, 0))"),'blue',K,1,o+[e1(150)]);A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(90, 0, 0) | move(0, {-G-8}, 0))"),'blue',K,1,o+[e1(-120)])
    A('b14L',T(by(h8,G+22,1,120,14)),'steel',K,1,o+[e1(290)]);A('n14',T(ny(h8,-G-22,1,14)),'steel',K,1,o+[e1(-165)]);A('spa',T(add(*[ring(12,7,2*G-.4,'y',x,0,z) for x,z in h8])),'steel',K,1,o)
    for s,dy in((1,125),(-1,-110)): A('ucfl206',J(f"(({u6}) | rot({-90*s}, 0, 0) | move(0, {s*(G+8)}, 0))"),'blue',K,1,o+[e1(dy)])
    A('b14L',J(by(f6,G+22,1,120,14)),'steel',K,1,o+[e1(260)]);A('n14',J(ny(f6,-G-22,1,14)),'steel',K,1,o+[e1(-155)])
    A('pin',J(add(*[ring(11,7,2*G-.4,'y',x,0,0) for x,_ in f6])),'steel',K,1,o)
    A('shaft30',cyl(15,2*(G+8+42),'y',BX,YR,BZ,40),'steel',K,1,[(5,5.4,(0,240,0)),roc])
    # ---- 前中摇臂（关节坐标，X 顺着斜梁）
    K='bogie';o=[bog];hi=XEB+112;zb=-JO
    sd=XZ(SADH,11);fh=[(XEB+((XF+x-EX)+z)*r2,zb+(z-(XF+x-EX))*r2) for x,z in FBH];mh=[(MA+44,zb-22.5),(MA+98,zb+22.5)];sk2=[(32,0),(-32,0)]
    A('beamb',cut(J(cut(p80('x',hi-LO,(LO+hi)/2,0,zb),*hy(sd+fh+mh,21),*[cyl(4.5,24,'z',x,0,45+zb,20) for x in(32,-32)])),box(EX-250,EX+250,YR-60,YR+60,PZ+45,PZ+300)),'alu',K,1,o)
    for q in(box(236,380,-5,5,zb-44.7,zb-43),box(208,338,-5,5,zb+43,zb+44.7),box(MA+122,-172,-5,5,zb+43,zb+44.7)): A('slotcap',J(q),'black',K,1,o)
    A('endcap',J(add(box(LO-3,LO,-22.5,22.5,zb-45,zb+45),box(LO-.1,LO+10,-19.8,19.8,zb-11.8,zb+11.8))),'black',K,1,o+[(8.35,9,(-45,0,-45))])
    A('slv',J(add(*[ring(10,5.15,44.6,'y',x,0,z) for x,z in sd+mh])),'steel',K,1,o)
    for yy,dy in(((22.5,27.5),60),((-27.5,-22.5),-50)): A('sad',J(plate(SAD,SADH,*yy)),'steel',K,1,o+[e1(dy)])
    A('b10L',J(by(sd,27.5,1,70,10)),'steel',K,1,o+[e1(150)]);A('n10',J(ny(sd,-27.5,1,10)),'steel',K,1,o+[e1(-90)])
    q=60*r2;A('sk',J(cut(add(box(-42,42,-14,14,45-JO,57-JO),box(-24,24,-14,14,45-JO,18)),cyl(15.12,60,'y',0,0,0,64),*[cyl(4.5,60,'z',x,0,50-JO,20) for x in(32,-32)])),'blue',K,1,o+[e2(-q,0,q)])
    A('b8s',J(add(bz(sk2,58.6-JO,1,25,8),*[ring(8,4.2,1.6,'z',x,0,57.8-JO) for x,_ in sk2])),'steel',K,1,o+[e2(-2.2*q,0,2.2*q)])
    F=lambda e:f"(({e}) | rot(0, 45, 0) | move(0, {YR}, {R}))";mz=XZ(MXH,11)
    for yy,dy in(((22.5,30.5),50),((-30.5,-22.5),-45)): A('mxp',F(cut(plate(MXP,MXH,*yy),*KEYH(*yy))),'steel',K,1,o+[e1(dy)])
    A('b10L',F(by(mz,30.5,1,80,10)),'steel',K,1,o+[e1(145)]);A('n10',F(ny(mz,-30.5,1,10)),'steel',K,1,o+[e1(-85)]);A('col25',F(ring(COL,AX/2,16,'y',0,14.5,0)),'blue',K,1,o+[(EXP,8.35,(-110,0,-110))])
    # ---- 车身：每个接头一颗 M8，头藏在型材槽里，另一头拧进端面（卖家攻好丝）；面板插在槽里
    K='body';h=15;up=(7,8,(0,0,120));dnn=(7,8,(0,0,-120));yb=BW-h;PM=-33          # PM：插进槽里的面板往里缩的量
    ends=lambda x,z:[cyl(4.2,60,'y',x,s*(BW-30),z,20) for s in(1,-1)]
    def hd(ax,x,y,z,d): return add(cyl(4,26,ax,*[c+(d*(-10.5 if a==ax else 0)) for a,c in zip('xyz',(x,y,z))],20),cyl(7,4.2,ax,*[c+(d*(5.6 if a==ax else 0)) for a,c in zip('xyz',(x,y,z))],24))      # (x,y,z)=接合面，d=头在哪边
    xs=(X0+h,PX-SKB,PX+SKB,X1-h);sx=(-60,-20,20,60)
    crs=[(X0+h,Z0+h,dnn,-45),(X1-h,Z0+h,dnn,45),(X0+h,Z1-h,up,-45),(X1-h,Z1-h,up,45),(EBX-EBH[0],Z0+h,dnn,-28),(EBX+EBH[0],Z0+h,dnn,-10),(115,Z0+h,dnn,14),(185,Z0+h,dnn,28),(DX-49.5,Z1-h,up,0),(DX+49.5,Z1-h,up,0)]
    for z,mv,q in((Z0+h,dnn,1),(Z1-h,up,-1)):
        A('railx',prof('x',X1-X0,(X0+X1)/2,yb,z,30),'alu',K,1,[mv,(EXP,EX2,(0,60,0))])
        A('b8e',add(*[hd('z',x,yb,z+q*15,-q) for x in xs]),'steel',K,1,[mv,(EXP,EX2,(0,60,0))])
        A('b8e',add(*[hd('y',c[0],BW-30,c[1],1) for c in crs if abs(c[1]-z)<1]),'steel',K,1,[mv,(EXP,EX2,(0,60,0))])
    for x,d in zip(xs,sx): A('post',cut(prof('z',Z1-Z0-60,x,yb,(Z0+Z1)/2,30),*[cyl(4.2,60,'z',x,yb,z,20) for z in(Z0+30,Z1-30)]),'alu',K,1,[(EXP,EX2,(d,0,0)),*([(EX2,9,(0,45,0))] if abs(d)>30 else [])])
    for x,z,mv,d in crs: A('raily',cut(prof('y',2*BW-60,x,0,z,30),*ends(x,z)),'alu',K,0,[mv,(EX2,9,(d,0,0))])
    # 主转轴座：现成的 SK40 倒挂在上面那根前后梁下面，车的重量是往下压着它的
    A('sk40',M(cut(add(box(-57,57,-18,18,45,60),box(-30,30,-18,18,-36,50)),cyl(20.1,60,'y',0,0,0,48),*[cyl(5.2,40,'z',x,0,50,20) for x in(45,-45)]),PX,yb,PZ),'blue',K,1,[(7.2,7.6,(0,80,0))])
    A('b8s',M(add(bz([(45,0),(-45,0)],43,-1,25,8),*[ring(12,4.2,2,'z',x,0,44) for x in(45,-45)]),PX,yb,PZ),'steel',K,1,[(7,7.2,(0,0,-13)),(7.2,7.6,(0,80,0))])
    A('shaft40',cut(cyl(20,2*(YR+G+59),'y',PX,0,PZ,48),cyl(12,2*(YR+G+65),'y',PX,0,PZ,40)),'steel',K,0)
    ez=Z0+30;q0,q1,qy,qh,ql=EB;zl=ez+qh-ql      # 防水盒直接坐在两根横梁上，电路全在里面
    mvb=[(3.45,3.55,(140,0,0)),(3.55,3.68,(0,0,268)),(3.68,3.7,(-12,0,0)),(3.7,3.85,(0,0,252)),up]
    A('ebox',cut(box(q0,q1,-qy,qy,ez,zl),box(q0+4,q1-4,-qy+4,qy-4,ez+5,zl+5),*[cyl(16.25,20,'x',q0,y,ez+50,32) for y in(110,66,22,-22,-66,-110)],*[cyl(3.3,20,'z',EBX+a*EBH[0],s*EBH[1],ez,16) for a in(1,-1) for s in(1,-1)]),'alu',K,0,mvb)
    A('eboxl',cut(box(q0,q1,-qy,qy,zl,ez+qh),box(q0+4,q1-4,-qy+4,qy-4,zl-5,ez+qh-4)),'alu',K,0,[(3.35,3.4,(0,0,30)),*mvb])
    A('gland',add(*[ring(20,13,22,'x',q0-11,y,ez+50) for y in(110,66,22,-22,-66,-110)]),'black',K,0,mvb)
    A('b6',bz([(EBX+a*EBH[0],s*EBH[1]) for a in(1,-1) for s in(1,-1)],ez+5,1,13,6),'steel',K,0,[(3.4,3.45,(0,0,15)),*mvb])
    for x in STX: A('strap',cut(add(box(x-12.5,x+12.5,-140,140,ez+126,ez+128),*[box(x-12.5,x+12.5,min(s*138,s*140),max(s*138,s*140),ez,ez+128) for s in(1,-1)],*[box(x-12.5,x+12.5,min(s*138,s*163),max(s*138,s*163),ez,ez+2) for s in(1,-1)]),*[cyl(4.5,9,'z',x,s*151,ez+1,20) for s in(1,-1)]),'black',K,0,[(3.1,3.25,(0,0,720)),up])
    A('b8s',bz([(x,s*151) for x in STX for s in(1,-1)],ez+2,1,10,8),'steel',K,0,[(3,3.1,(0,0,30)),(3.1,3.25,(0,0,720)),up])
    A('batt',box(95,205,-138,138,ez,ez+126),'red',K,0,[(3.25,3.4,(0,0,690)),up])
    # 盒里：小主机 117×112×51；六个轮子驱动器按 118×76×33 占位，叠两层；保险和降压；上面一层是转向驱动和控制板
    A('pc',box(-106,11,10,122,ez+5,ez+56),'black',K,0,mvb+[(EXP,EX2,(0,0,0))])
    A('drv',add(*[box(x0,x1,y0,y1,ez+5+k*33,ez+38+k*33) for k in(0,1) for x0,x1,y0,y1 in((13,88,1,118),(13,88,-118,-1),(-106,11,-132,-56))],box(-100,5,-50,4,ez+5,ez+56),box(-100,5,-130,-20,ez+75,ez+79),*[cyl(4,75-z_,'z',x,y,ez+(75+z_)/2,16) for x in(-92,-3) for y,z_ in((-28,56),(-122,71))]),'pcb',K,0,mvb)
    bpt=[(DX+49.5,0),(DX-49.5,0)]
    A('ucfl205',M(fl((66,36),35.8,24,25,99,16),DX,0,Z1),'blue',K,0,[(4.4,5,(0,0,160)),up]);A('b8s',bz(bpt,Z1+17,1,25,8),'steel',K,0,[(4.4,5,(0,0,235)),up]);A('bush',add(*[f_ for x,_ in bpt for f_ in(ring(7.95,4.2,14,'z',x,0,Z1+7),ring(14,4.2,3,'z',x,0,Z1+15.5))]),'steel',K,0,[(4.4,5,(0,0,195)),up])
    A('ucfl205',M(f"({fl((66,36),35.8,24,25,99,16)} | scale(1, 1, -1))",DX,0,Z1-30),'blue',K,0,[(4.4,5,(0,0,-80)),up]);A('b8s',bz(bpt,Z1-47,-1,25,8),'steel',K,0,[(4.4,5,(0,0,-145)),up]);A('bush',add(*[f_ for x,_ in bpt for f_ in(ring(7.95,4.2,14,'z',x,0,Z1-37),ring(14,4.2,3,'z',x,0,Z1-45.5))]),'steel',K,0,[(4.4,5,(0,0,-110)),up])      # 双 UCFL205 轴承：上下夹着同一对顶横梁，跨距 60
    # 相机立柱直接锁在前 3030 横梁上（不压在 3mm PC 顶盖上，防抖动），顶盖可单独往上提
    cx=X1-15;SM=DX+62;lid=[(2.5,2.55,(0,0,45)),(2.55,2.6,(-43,0,0)),(2.6,2.9,(0,0,715)),up];cmv=[(3.9,4,(0,0,620)),up]      # SM=顶盖前后两片的缝，正好在横梁上
    tray=lambda t_:f"(({box(3,33,-85 if t_>0 else -12,12 if t_>0 else 85,-36,-28)}) | rot(0, 0, {t_}) | move({cx-6}, {(1 if t_>0 else -1)*72}, {Z1+143}))"
    A('campost',cut(add(xzp([(cx-20,Z1),(cx+15,Z1),(cx+15,Z1+40),(X1+62,Z1+107),(X1+62,Z1+115),(cx-20,Z1+115)],-26,26),box(cx-15,cx+15,-52,52,Z1,Z1+12),tray(35),tray(-35)),*[cyl(4.4,40,'z',cx,s*41,Z1,20) for s in(1,-1)]),'orange',K,0,cmv)
    A('b8s',bz([(cx,41),(cx,-41)],Z1+12,1,20,8),'steel',K,0,cmv+[(EXP,9,(0,0,35))])
    for t in(35,-35):
        f=lambda e:f"(({e}) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, {Z1+143}))"
        A('cam',f(box(5,31,-85,85,-28,28)),'orange',K,0,cmv+[(EXP,9,(0,0,60))]);A('lens',f(add(*[cyl(15,8,'x',35.1,d,0,40) for d in(50,-50)])),'black',K,0,cmv+[(EXP,9,(0,0,60))])
    K='pan';c=3
    A('pant',cut(box(SM+1,X1-24,-BW-c,BW+c,Z1,Z1+4),box(X1-38,X1,-54,54,Z1-5,Z1+9),box(X1-50,X1-30,-16,16,Z1-5,Z1+9),cyl(71.6,20,'z',DX,0,Z1,64),*[cyl(4.5,20,'z',x,y,Z1,20) for x,y in((X1-50,yb),(X1-50,-yb),(-60,yb),(-60,-yb))]),'teal',K,0,lid);A('b8s',bz([(X1-50,yb),(X1-50,-yb),(-60,yb),(-60,-yb)],Z1+4,1,12,8),'steel',K,0,[(2.05,2.3,(0,0,800)),up])
    # 顶盖后框：套着平衡杆轴承，平时不拆
    A('pant',cut(box(X0-c,SM-1,-BW-c,BW+c,Z1,Z1+4),cyl(67,20,'z',DX,0,Z1,64),*[cyl(4.5,20,'z',X0+h,y,Z1,20) for y in(25,-25)]),'teal',K,0,[(7,7.4,(0,0,50)),up])
    A('b8s',bz([(X0+h,25),(X0+h,-25)],Z1+4,1,12,8),'steel',K,0,[(6.8,7,(0,0,30)),(7,7.4,(0,0,50)),up])
    ZP=(Z0+23,Z1-23);PSM=PZ-38      # 中块上边：正好到 SK40 下面，扳手伸得进去
    for a,b_,d,hx,hz,hr in((X0+23,PX-SKB-8,-40,-130,672,11),(PX+SKB+8,X1-23,40,92,576,12.8)): A('pans',cut(box(a,b_,yb-1.5,yb+1.5,*ZP),cyl(hr,20,'y',hx,yb,hz,40)),'teal',K,1,[(EXP,EX2,(d,0,0))])
    A('pans',box(PX-SKB+8,PX+SKB-8,yb-1.5,yb+1.5,Z0+23,PSM),'teal',K,1)
    for x,k,d in((X1-h,'panf',60),(X0+h,'panb',-60)): A(k,cut(box(x-1.5,x+1.5,-BW+23,BW-23,*ZP),*[box(x-9,x+9,*sorted((s*(BW-32),s*BW)),*zz) for s in(1,-1) for zz in((Z0,Z0+30.2),(Z1-30.2,Z1))],*([cyl(11.25,20,'x',x,-120,690,32)] if k=='panb' else [])),'teal',K,0,[(EXP,EX2,(d,0,0))])
    A('estop',add(cyl(20,16,'x',X0+h-19.5,-120,690,40),cyl(16,10,'x',X0+h-6.5,-120,690,40),cyl(11,40,'x',X0+h+15,-120,690,32),box(X0+h+1.5,X0+h+6,-134,-106,676,704)),'red',K,0,[(EXP,EX2,(-60,0,0))])
    # ---- 平衡杆（降低偏心至 DZ=EYE=830 + 贯穿 165mm 轴穿过双 UCFL205 + 鱼眼关节拉杆）
    K='bar';ub=[(4.4,5,(0,0,300)),up]
    A('bar',cut(prof('y',2*LY+30,DX,0,DZ,30),*[cyl(5.2,34,'z',DX,s*LY,DZ+8,20) for s in(1,-1)]),'alu',K,0,ub+[(EXP,9,(0,0,40))]);A('shaft25',cyl(12.5,130,'z',DX,0,DZ-80.5,32),'steel',K,0,ub+[(EXP,9,(0,0,-45))])
    # 挡雨帽：打印的，套在 25 轴上，夹在轴承内圈和法兰轴座中间，跟着轴一起转，罩住顶盖上的口子
    A('rcap',M(cut(add(cyl(71,2.4,'z',0,0,37.2,64),cut(cyl(71,29,'z',0,0,22.5,64),cyl(68.6,40,'z',0,0,22.5,64))),cyl(12.65,20,'z',0,0,37,48)),DX,0,Z1),'orange',K,0,ub+[(EXP,9,(0,0,-75))])
    A('shf',M(cut(add(cyl(36,10,'z',0,0,-20.5,40),cyl(20,20,'z',0,0,-30.5,40)),cyl(12.62,80,'z',0,0,-30,48),*[cyl(3.5,30,'z',0,y,-20.5,20) for y in(28,-28)]),DX,0,DZ),'red',K,0,ub)
    A('b6',bz([(DX,28),(DX,-28)],DZ-25.5,-1,18.4,6),'steel',K,0,ub+[(EXP,9,(0,0,-50))])
    K='rod';zr=EYE;ru=[(4.4,5,(0,0,430)),up];ly=LY
    A('rod',cut(add(cyl(5,PX-DX-24,'x',(PX+DX)/2,ly,zr,24),cyl(14,14,'z',DX,ly,zr,32),cyl(14,14,'y',PX,ly,zr,32)),cyl(5.2,30,'z',DX,ly,zr,24),cyl(5.2,30,'y',PX,ly,zr,24)),'steel',K,1,ru)      # M10 鱼眼关节轴承拉杆
    A('b10e',by([(PX,zr)],ly+7,1,40,10),'steel',K,1,[(4,4.4,(0,75,0)),*ru]);A('n10',ny([(PX,zr)],YR-G-8,1,10),'steel',K,1,[(4,4.4,(0,-45,0)),*ru])
    A('b10e',bz([(DX,ly)],zr+7,1,55,10),'steel',K,1,[(4,4.4,(0,0,50)),*ru])      # M10 穿过鱼眼拧进平衡杆顶面
    A('n10',cut(cyl(9.4,8,'z',DX,ly,DZ-19,6),cyl(5.25,20,'z',DX,ly,DZ-19,20)),'steel',K,1,[(4,4.2,(0,0,-14)),(4.2,4.4,(0,70,0)),*ru])
    b.CNC=dict(后梁=(xa,xb,ra+rb),斜梁=(LO,hi,sd+fh+mh),前后梁=(X0,X1,list(xs),[c for c in crs]))
    return P
STEPS=['把车架起来，松开轮子轴上的轴环，六个轮子往外抽', '每个转向头松开三四颗穿梁的螺丝，电机、轴承、腿整个头往外拿', '松开顶盖四颗螺丝，顶盖抬起来往后让一点就能拿走，不用动相机', '松开电池绑带拿出电池；打开防水盒，松四颗螺丝，整个盒子往前、往上提出来；最后松两颗螺丝可以拆相机立柱', '松开拉杆两头，拉杆、平衡杆和轴承往上拿', '抽出关节轴，前面的斜梁往前下方拿开', '整个主摇臂从大钢轴上往外滑出来', '松开 SK40 轴座，车身上下两圈分开；转向头里往上提出电机，往下抽出腿', '全部散开：先抽螺丝，再分开板子；面板从槽里退出来']
