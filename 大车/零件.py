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
        A('upl',T(upl()),'steel',par,1,md)
        A('stbak',T(plate(STBAK,STBAKH,-30.5,-22.5)),'steel',par,1,[(1,1.3,(0,-20,0))]+base)
        A('slv',T(add(*[ring(8,5.15,44.6,'y',a,0,z) for a,z in BH])),'steel',par,1,base)
        A('b10L',T(add(by([q for q in BH if q not in BKT],UY+3,1,80,10),by(BKT,UY+6,1,83,10))),'steel',par,1,md+[e1(110)])
        A('n10',T(ny(BH,-30.5,1,10)),'steel',par,1,[(1,1.3,(0,-45,0))]+base)
        A('wash',T(add(*[ring(BWR(a),5.2,3,'y',a,UY+1.5,z) for a,z in BH if (a,z) not in BKT])),'steel',par,1,md+[e1(60)])
        A('b14s',T(by(B14,22.5,-1,25,14)),'steel',par,1,md+[e1(-60)])
        up1=lambda dz:md+[(7.4,7.65,(0,0,dz))]
        A('mplt',T(mplt()),'steel',par,1,up1(90))
        for a,z in BKT:      # 4040 角码：竖边由穿梁的 M10 夹住，横边托着电机座板
            rb=lambda x0:f"(extrude2d([({UY+5}, {UZ1-38}), ({UY+38}, {UZ1-5}), ({UY+5}, {UZ1-5})], {x0}, {x0+4}) | rot(90, 0, 0) | rot(0, 0, 90))"
            A('mblk',T(cut(add(box(a-16,a+16,UY,UY+6,UZ1-40,UZ1),box(a-16,a+16,UY,UY+40,UZ1-6,UZ1),rb(a-16),rb(a+12)),cyl(5.3,20,'y',a,UY+3,z,20),cyl(4.3,20,'z',a,BKY,UZ1-3,20))),'alu',par,1,md+[e1(55)])
        A('b8c',T(add(*[add(cyl(8,4.8,'z',a,BKY,ZM-2.5,24),cyl(4,25,'z',a,BKY,ZM-12.5,20)) for a,_ in BKT])),'steel',par,1,up1(120))
        A('n8',T(add(*[cut(cyl(7.5,6.4,'z',a,BKY,UZ1-9.2,6),cyl(4.25,20,'z',a,BKY,UZ1-9,20)) for a,_ in BKT])),'steel',par,1,up1(-45)+[e1(150)])
        A('pad',T(cut(box(-125,-45,MY-16,MY+16,ZM,ZM+9),cyl(31.05,200,'x',-88,MY,ZM+35,48))),'black',par,1,up1(130))
        # GW6280 按卖家的图：三个凸脚朝下，电机中心比脚底高 35、离输出轴 35，直径 62，全长 176
        mot=cut(add(cyl(36,35,'z',0,O,ZM+29.5,48),cyl(13,14,'z',0,O,ZM+9,32),*[cyl(9,14,'z',a,O+c,ZM+7,20) for a,c in M6],*[f"(box(0, 25.4, -2.5, 2.5, 4, 13) | rot(0, 0, {q}) | move(0, {O}, {ZM}))".replace('box(0, 25.4, -2.5, 2.5, 4, 13)',box(0,25.4,-2.5,2.5,4,13)) for q in(-90,30,150)],cyl(31,100,'x',-82,MY,ZM+35,48)+" | bevel(outer_rim, 5, segs=2)",cyl(14,60,'x',-12,MY,ZM+35,32),cyl(8,12,'x',-134,MY,ZM+35,24),cyl(5,40,'z',0,O,ZM-16,24)),*[cyl(3.15,20,'z',a,O+c,ZM,20) for a,c in M6])
        A('smotor',T(mot),'blue',par,1,up1(165));A('b6',T(bz([(a,O+c) for a,c in M6],UZ1,-1,17,6)),'steel',par,1,up1(60))
        # 电机盖子：照着电机外形放大一圈的薄壳（离电机 2、壳厚 2.5），一头一尾各一颗 M5，松开就能直着往上提
        def skin(o,z0): return [cyl(36+o,47+o-z0,'z',0,O,ZM+(47+o+z0)/2,56),cyl(31+o,108+2*o,'x',-86,MY,ZM+35,56),box(-140-o,-32+o,MY-31-o,MY+31+o,ZM+z0,ZM+35),cyl(14+o,54+o,'x',(o-36)/2+9,MY,ZM+35,40),box(-36,18+o,MY-14-o,O,ZM+z0,ZM+35)]
        cap=add(cut(add(*skin(4.5,0),*[cyl(6.5,3,'z',a,c,ZM+1.5,24) for a,c in CPH],box(28,48,O-10.5,O+2.5,ZM,ZM+3),box(-151.5,-138,MY-6.5,MY+6.5,ZM,ZM+3)),*skin(2,-20),*[cyl(2.7,20,'z',a,c,ZM,16) for a,c in CPH],box(-160,-135,MY+16,MY+26,ZM-5,ZM+8)))
        cm=[(7.15,7.4,(0,0,330))]
        A('mcap',T(cap),'alu',par,1,md+cm);A('b5',T(bz(CPH,ZM+3,1,10,5)),'steel',par,1,md+[(7,7.15,(0,0,20)),*cm])
        # 角度传感器：轴环外面套一圈打印齿轮，带动旁边的小齿轮，小齿轮轴上的磁铁对着芯片
        A('enc',T(cut(add(box(-64,-32,UY,UY+5,-36,0),box(-64,-32,UY,O+14,-36,-24),cyl(14,10,'z',-47.2,O,-44,40),cyl(3,16,'z',-47.2,O,-36,16)),*[cyl(2.6,20,'y',a,UY+3,z,16) for a,z in ENH])),'orange',par,1,md+[(8.5,9,(0,75,0))])
        A('b5',T(by(ENH,UY+5,1,12,5)),'steel',par,1,md+[(8.5,9,(0,105,0))])
        A('gear',TS(ring(33,27,10,'z',0,0,-44)),'orange',S,1,md+[(7.65,8,(0,90,0))])
        for z in(ZU,ZL): A('ucp',T(cut(ucp(z),cyl(15.12,80,'z',0,O,z,64),*[cyl(7.1,18,'y',x,UY+9,z,24) for x in(33,-33)])),'blue',par,1,md+[(8.5,9,(0,130,0))])
        A('coup',TS(cut(cyl(27.5,68,'z',0,0,4,48),cyl(15.12,40,'z',0,0,-14,48),cyl(5.12,60,'z',0,0,30,32))),'red',S,1,md+[(7.65,8,(0,120,0))])
        A('col30',TS(ring(27,15.05,15,'z',0,0,-43.5)),'blue',S,1,md+[(7.65,8,(0,90,0))])      # 上轴承上方 30 开口夹紧轴环（防轮子悬空下落）
        A('t51106',TS(ring(23.5,15.05,11,'z',0,0,-226.5)),'red',S,1,md+[(7,7.5,(0,0,-120))])  # 51106 推力球轴承（扛 2889N 竖向冲击！）
        A('tspc',TS(ring(22,15.05,8,'z',0,0,-236)),'steel',S,1,md+[(7,7.5,(0,0,-140))])       # 8mm 推力隔套（压在 SK30 顶面）
        lm=md+[(7,7.5,(0,0,-250))];dn2=(EXP,EX2,(0,0,-150));ax=[(LX,R-PZ+z) for _,z,_2 in AXH];s4=[(y,z) for y,z,_ in SKH]
        A('shaft30',TS(cyl(15,4-SB,'z',0,0,(SB+4)/2,40)),'steel',S,1,lm)
        for z in(-254,-334): A('sk',TS(cut(sk(z),cyl(15.12,60,'z',0,0,z,64),*[cyl(5.4,60,'x',SKX+6,y,z,20) for y in(32,-32)])),'blue',S,1,lm+[dn2,(8.6,9,(70*m,0,0))])
        A('b10L',TS(bx(s4,SKX+12,1,77,10)),'steel',S,1,lm+[dn2,(8.5,9,(170*m,0,0))]);A('n10',TS(nx(s4,LX-30.5,1,10)),'steel',S,1,lm+[dn2,(8.5,9,(-85*m,0,0))])
        A('skp',TS(cut(box(LX-30.5,LX-22.5,-43,43,-348,-240),*[cyl(5.5,30,'x',LX-26,y,z,20) for y,z in s4])),'steel',S,1,lm+[dn2,(8.5,9,(-45*m,0,0))])
        A('leg',TS(cut(prof('z',LT-(R-25-PZ),LX,0,(LT+R-25-PZ)/2),*hy(ax,16.2))),'alu',S,1,lm+[dn2])
        A('slv',TS(add(*[ring(8,5.15,44.6,'y',a,0,z) for a,z in ax])),'steel',S,1,lm+[dn2])
        for yy,dy in(((22.5,30.5),45),((-30.5,-22.5),-40)): A('axp',TS(M(cut(plate(AXP,AXH,*yy),*KEYH(*yy)),0,0,R-PZ)),'steel',S,1,lm+[dn2,(8.5,9,(0,dy,0))])
        A('b10L',TS(by(ax,30.5,1,72,10)),'steel',S,1,lm+[dn2,(8.5,9,(0,145,0))]);A('n10',TS(ny(ax,-30.5,1,10)),'steel',S,1,lm+[dn2,(8.5,9,(0,-80,0))])
        A('col25',TS(ring(23,12.5,15,'y',0,4,R-PZ)),'blue',S,1,lm+[dn2])      # 25 双开夹紧轴环（取代顶丝轴环）
    # ---- 主摇臂（原点=主转轴）
    T=lambda e:M(e,PX,YR,PZ);K='rocker';o=[roc];ra=XZ(ARMH,11);h8=XZ(ARMH,15);f6=[(58.5,0),(-58.5,0)];J=lambda e:bg(e)
    rb=[(XR-PX-x,z) for x,z in RBH];xa,xb=XR-85-PX,-62
    A('beamr',T(cut(p80('x',xb-xa,(xa+xb)/2,0,0),*hy(ra+rb,16.2))),'alu',K,1,o)
    A('slv',T(add(*[ring(8,5.15,44.6,'y',x,0,z) for x,z in ra])),'steel',K,1,o)
    A('arm',T(plate(ARM,ARMH,G,G+8)),'steel',K,1,o+[e1(70)]);A('armi',T(plate(ARMI,ARMIH,-G-8,-G)),'steel',K,1,o+[e1(-60)])
    for s,dy in((1,30),(-1,-25)): A('armp',T(plate(ARMP,ARMPH,s*22.5 if s>0 else -G,G if s>0 else -22.5)),'steel',K,1,o+[e1(dy)])      # 8mm 整块铝垫板取代 4 片平垫
    A('b10L',T(by(ra,G+8,1,90,10)),'steel',K,1,o+[e1(230)]);A('n10',T(ny(ra,-G-8,1,10)),'steel',K,1,o+[e1(-105)])
    u8=fl((87.5,50),51,30,40,144,15);u6=fl((74,40),40,25,30,117,13)
    A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(-90, 0, 0) | scale(1, 1, -1) | move(0, {G+8}, 0))"),'blue',K,1,o+[e1(150)]);A('ucfl208',T(f"(({u8}) | rot(0, 0, 67.5) | rot(90, 0, 0) | move(0, {-G-8}, 0))"),'blue',K,1,o+[e1(-120)])
    A('b14L',T(by(h8,G+22,1,120,14)),'steel',K,1,o+[e1(290)]);A('n14',T(ny(h8,-G-22,1,14)),'steel',K,1,o+[e1(-165)]);A('spa',T(add(*[ring(12,7,2*G-.4,'y',x,0,z) for x,z in h8])),'steel',K,1,o)
    for s,dy in((1,125),(-1,-110)): A('ucfl206',J(f"(({u6}) | rot({-90*s}, 0, 0) | move(0, {s*(G+8)}, 0))"),'blue',K,1,o+[e1(dy)])
    A('b12L',J(by(f6,G+22,1,120,12)),'steel',K,1,o+[e1(260)]);A('n12',J(ny(f6,-G-22,1,12)),'steel',K,1,o+[e1(-155)])
    A('pin',J(add(*[ring(15,6,2*G-.4,'y',x,0,0) for x,_ in f6])),'steel',K,1,o)
    A('shaft30',cyl(15,2*(G+8+42),'y',BX,YR,BZ,40),'steel',K,1,[(5,5.4,(0,240,0)),roc])
    # ---- 前中摇臂（关节坐标，X 顺着斜梁）
    K='bogie';o=[bog];hi=XEB+112;zb=-JO
    sd=XZ(SADH,11);fh=[(XEB+((XF+x-EX)+z)*r2,zb+(z-(XF+x-EX))*r2) for x,z in FBH];mh=[(MA+44,zb-22.5),(MA+98,zb+22.5)];sk2=[(32,0),(-32,0)]
    A('beamb',cut(J(cut(p80('x',hi-LO,(LO+hi)/2,0,zb),*hy(sd+fh+mh,16.2),*[cyl(5.4,24,'z',x,0,45+zb,20) for x in(32,-32)])),box(EX-250,EX+250,YR-60,YR+60,PZ+45,PZ+300)),'alu',K,1,o)
    A('slv',J(add(*[ring(8,5.15,44.6,'y',x,0,z) for x,z in sd+mh])),'steel',K,1,o)
    for yy,dy in(((22.5,27.5),60),((-27.5,-22.5),-50)): A('sad',J(plate(SAD,SADH,*yy)),'steel',K,1,o+[e1(dy)])
    A('b10L',J(by(sd,27.5,1,66,10)),'steel',K,1,o+[e1(150)]);A('n10',J(ny(sd,-27.5,1,10)),'steel',K,1,o+[e1(-90)])
    q=60*r2;A('sk',J(cut(add(box(-42,42,-14,14,45-JO,57-JO),box(-24,24,-14,14,45-JO,18)),cyl(15.12,60,'y',0,0,0,64),*[cyl(5.4,60,'z',x,0,50-JO,20) for x in(32,-32)])),'blue',K,1,o+[e2(-q,0,q)])
    A('b10s',J(bz(sk2,57-JO,1,21,10)),'steel',K,1,o+[e2(-2.2*q,0,2.2*q)])
    F=lambda e:f"(({e}) | rot(0, 45, 0) | move(0, {YR}, {R}))";mz=XZ(MXH,11)
    for yy,dy in(((22.5,30.5),50),((-30.5,-22.5),-45)): A('mxp',F(cut(plate(MXP,MXH,*yy),*KEYH(*yy))),'steel',K,1,o+[e1(dy)])
    A('b10L',F(by(mz,30.5,1,72,10)),'steel',K,1,o+[e1(145)]);A('n10',F(ny(mz,-30.5,1,10)),'steel',K,1,o+[e1(-85)]);A('col25',F(ring(22,12.5,15,'y',0,4,0)),'blue',K,1,o)
    # ---- 车身：每个接头一颗 M8，头藏在型材槽里，另一头拧进端面（卖家攻好丝）；面板插在槽里
    K='body';h=15;up=(7,8,(0,0,120));dnn=(7,8,(0,0,-120));yb=BW-h;PM=-33          # PM：插进槽里的面板往里缩的量
    ends=lambda x,z:[cyl(4.2,60,'y',x,s*(BW-30),z,20) for s in(1,-1)]
    def hd(ax,x,y,z,d): return add(cyl(4,26,ax,*[c+(d*(-10.5 if a==ax else 0)) for a,c in zip('xyz',(x,y,z))],20),cyl(7,4.2,ax,*[c+(d*(5.6 if a==ax else 0)) for a,c in zip('xyz',(x,y,z))],24))      # (x,y,z)=接合面，d=头在哪边
    xs=(X0+h,PX-65,PX+65,X1-h);sx=(-60,-20,20,60)
    crs=[(X0+h,Z0+h,dnn,-45),(X1-h,Z0+h,dnn,45),(X0+h,Z1-h,up,-45),(X1-h,Z1-h,up,45),(PX,Z0+h,dnn,0),(115,Z0+h,dnn,14),(185,Z0+h,dnn,28),(DX-49.5,Z1-h,up,0),(DX+49.5,Z1-h,up,0),(DX-49.5,Z1-75,up,0),(DX+49.5,Z1-75,up,0)]      # 增加两根下轴承横梁(z=695)
    for z,mv,q in((Z0+h,dnn,1),(Z1-h,up,-1)):
        A('railx',prof('x',X1-X0,(X0+X1)/2,yb,z,30),'alu',K,1,[mv,(EXP,EX2,(0,60,0))])
        A('b8e',add(*[hd('z',x,yb,z+q*15,-q) for x in xs]),'steel',K,1,[mv,(EXP,EX2,(0,60,0))])
        A('b8e',add(*[hd('y',c[0],BW-30,c[1],1) for c in crs if abs(c[1]-z)<1]),'steel',K,1,[mv,(EXP,EX2,(0,60,0))])
    for x,d in zip(xs,sx): A('post',cut(prof('z',Z1-Z0-60,x,yb,(Z0+Z1)/2,30),*[cyl(4.2,60,'z',x,yb,z,20) for z in(Z0+30,Z1-30)]),'alu',K,1,[(EXP,EX2,(d,0,0)),*([(EX2,9,(0,45,0))] if abs(d)>30 else [])])
    for x,z,mv,d in crs: A('raily',cut(prof('y',2*BW-60,x,0,z,30),*ends(x,z)),'alu',K,0,[mv,(EX2,9,(d,0,0))])
    A('plt',M(plate(PLT,PLH,BW,BW+8),PX,0,PZ),'steel',K,1,[(7,7.6,(0,75,0))]);A('b8s',M(by(XZ(PLH,9),BW+8,1,15,8),PX,0,PZ),'steel',K,1,[(7,7.6,(0,125,0))])
    A('shf40',M(cut(add(xzp([(-34,-40),(-24,-48.5),(24,-48.5),(34,-40),(34,40),(24,48.5),(-24,48.5),(-34,40)],BW-14,BW),cyl(31,26,'y',0,BW-13,0,48)),cyl(20.1,80,'y',0,BW-13,0,48),*[cyl(5.4,60,'y',0,BW,z,20) for z in(40,-40)]),PX,0,PZ),'blue',K,1,[(7,7.6,(0,30,0))])
    A('b10s',M(by([(0,40),(0,-40)],BW+8,1,36,10),PX,0,PZ),'steel',K,1,[(7,7.6,(0,125,0))]);A('n10',M(ny([(0,40),(0,-40)],BW-14,1,10),PX,0,PZ),'steel',K,1,[(7,7.6,(0,8,0))])
    A('shaft40',cut(cyl(20,2*(YR+G+59),'y',PX,0,PZ,48),cyl(12,2*(YR+G+65),'y',PX,0,PZ,40)),'steel',K,0)
    A('batt',box(95,205,-138,138,Z0+30,Z0+156),'red',K,0,[(3,3.4,(0,0,470)),up]);A('pc',box(0,93,-90,90,Z0+16.5,Z0+72.5),'black',K,0,[(3.4,3.43,(0,0,18)),(3.43,3.6,(104,0,0)),(3.6,3.8,(0,0,390)),up]);A('drv',box(-290,-110,-130,130,Z0+16.5,Z0+43),'pcb',K,0,[(3.8,3.83,(0,0,18)),(3.83,3.92,(312,0,0)),(3.92,4,(0,0,292)),up])
    bpt=[(DX+49.5,0),(DX-49.5,0)]
    A('ucfl205',M(fl((66,36),32,24,25,99,13),DX,0,Z1),'blue',K,0,[(4.4,5,(0,0,160)),up]);A('b8s',bz(bpt,Z1+14,1,21,8),'steel',K,0,[(4.4,5,(0,0,215)),up])
    A('ucfl205',M(f"({fl((66,36),32,24,25,99,13)} | scale(1, 1, -1))",DX,0,Z1-90),'blue',K,0,[(4.4,5,(0,0,-80)),up]);A('b8s',bz(bpt,Z1-104,-1,21,8),'steel',K,0,[(4.4,5,(0,0,-120)),up])      # 双 UCFL205 轴承（跨距 90mm 扛 415Nm 倾覆弯矩）
    # 相机立柱直接锁在前 3030 横梁上（不压在 3mm PC 顶盖上，防抖动），顶盖可单独往上提
    cx=X1-15;lid=[(2.2,2.55,(420,0,0)),(2.55,2.9,(0,0,560)),up];cmv=[(2,2.2,(0,0,260)),(2.6,2.9,(0,0,360)),up]
    tray=lambda t_:f"(({box(3,33,-85 if t_>0 else -12,12 if t_>0 else 85,-36,-28)}) | rot(0, 0, {t_}) | move({cx-6}, {(1 if t_>0 else -1)*72}, {Z1+143}))"
    A('campost',cut(add(xzp([(cx-20,Z1),(cx+15,Z1),(cx+15,Z1+40),(X1+62,Z1+107),(X1+62,Z1+115),(cx-20,Z1+115)],-26,26),box(cx-15,cx+15,-52,52,Z1,Z1+10),tray(35),tray(-35)),*[cyl(4.4,40,'z',cx,s*41,Z1,20) for s in(1,-1)]),'orange',K,0,cmv)
    A('b8s',bz([(cx,41),(cx,-41)],Z1+10,1,17.5,8),'steel',K,0,cmv+[(EXP,9,(0,0,35))])
    for t in(35,-35):
        f=lambda e:f"(({e}) | rot(0, 0, {t}) | move({cx-6}, {(1 if t>0 else -1)*72}, {Z1+143}))"
        A('cam',f(box(5,31,-85,85,-28,28)),'orange',K,0,cmv+[(EXP,9,(0,0,60))]);A('lens',f(add(*[cyl(15,8,'x',35.1,d,0,40) for d in(50,-50)])),'black',K,0,cmv+[(EXP,9,(0,0,60))])
    K='pan';c=3
    A('pant',cut(box(X0-c,X1-38,-BW-c,BW+c,Z1,Z1+4),box(X0-20,DX+68,-40,40,Z1-5,Z1+9),*[cyl(4.5,20,'z',x,y,Z1,20) for x,y in((X1-50,yb),(X1-50,-yb),(-60,yb),(-60,-yb))]),'teal',K,0,lid);A('b8s',bz([(X1-50,yb),(X1-50,-yb),(-60,yb),(-60,-yb)],Z1+4,1,11,8),'steel',K,0,[(2.05,2.2,(0,0,20)),(2.2,2.55,(420,0,0)),(2.55,2.9,(0,0,580)),up])
    # 顶盖后片：盖住给平衡杆轴承让出来的口子，往后抽
    rm=[(2.05,2.2,(-240,0,0)),(2.2,2.5,(0,0,500)),up];fo=[(DX-67.5,-15),(DX-37,-37.5),(DX+200,-37.5),(DX+200,37.5),(DX-37,37.5),(DX-67.5,15)]
    A('panr',cut(box(X0-c,DX+76,-52,52,Z1+4,Z1+7),xyp(fo,Z1,Z1+12),*[cyl(4.5,30,'z',X0+h,y,Z1,20) for y in(25,-25)]),'teal',K,0,rm);A('b8s',bz([(X0+h,25),(X0+h,-25)],Z1+7,1,14.5,8),'steel',K,0,[(2,2.05,(0,0,30)),*rm])
    ZP=(Z0+23,Z1-23)
    for a,b_,d in((X0+23,PX-73,-40),(PX+73,X1-23,40)): A('pans',box(a,b_,yb-1.5,yb+1.5,*ZP),'teal',K,1,[(EXP,EX2,(d,0,0))])
    A('pans',cut(box(PX-57,PX+57,yb-1.5,yb+1.5,*ZP),box(PX-35,PX+35,yb-9,yb+9,PZ-52,PZ+52)),'teal',K,1)
    for x,k,d in((X1-h,'panf',60),(X0+h,'panb',-60)): A(k,cut(box(x-1.5,x+1.5,-BW+23,BW-23,*ZP),*[box(x-9,x+9,*sorted((s*(BW-32),s*BW)),*zz) for s in(1,-1) for zz in((Z0,Z0+30.2),(Z1-30.2,Z1))]),'teal',K,0,[(EXP,EX2,(d,0,0))])
    for a,b_,d in((X0+23,PX-8,-22),(PX+8,107,7),(123,177,21),(193,X1-23,35)): A('pand',box(a,b_,-BW+23,BW-23,Z0+h-1.5,Z0+h+1.5),'teal',K,0,[dnn,(EX2,9,(d,0,0))])
    # ---- 平衡杆（降低偏心至 DZ=EYE=830 + 贯穿 165mm 轴穿过双 UCFL205 + 鱼眼关节拉杆）
    K='bar';ub=[(4.4,5,(0,0,300)),up]
    A('bar',cut(prof('y',2*LY+30,DX,0,DZ,30),*[cyl(5.2,34,'z',DX,s*LY,DZ+8,20) for s in(1,-1)]),'alu',K,0,ub+[(EXP,9,(0,0,40))]);A('shaft25',cyl(12.5,175,'z',DX,0,DZ-103,32),'steel',K,0,ub+[(EXP,9,(0,0,-45))])
    A('shf',M(cut(add(cyl(36,10,'z',0,0,-20.5,40),cyl(20,20,'z',0,0,-30.5,40)),cyl(12.62,80,'z',0,0,-30,48),*[cyl(4.3,30,'z',0,y,-20.5,20) for y in(28,-28)]),DX,0,DZ),'red',K,0,ub)
    A('b8s',bz([(DX,28),(DX,-28)],DZ-25.5,-1,18,8),'steel',K,0,ub+[(EXP,9,(0,0,-50))])
    K='rod';zr=EYE;ru=[(4.4,5,(0,0,430)),up];ly=LY
    A('rod',cut(add(cyl(5,PX-DX-24,'x',(PX+DX)/2,ly,zr,24),cyl(14,14,'z',DX,ly,zr,32),cyl(14,14,'y',PX,ly,zr,32)),cyl(5.2,30,'z',DX,ly,zr,24),cyl(5.2,30,'y',PX,ly,zr,24)),'steel',K,1,ru)      # M10 鱼眼关节轴承拉杆
    A('b10e',by([(PX,zr)],ly+7,1,40,10),'steel',K,1,[(4,4.4,(0,75,0)),*ru]);A('n10',ny([(PX,zr)],YR-G-8,1,10),'steel',K,1,[(4,4.4,(0,-45,0)),*ru])
    A('b8s',bz([(DX,ly)],zr+7,1,55,10),'steel',K,1,[(4,4.4,(0,0,50)),*ru])      # M10 穿过鱼眼拧进平衡杆顶面
    A('n10',cut(cyl(9.4,8,'z',DX,ly,DZ-19,6),cyl(5.25,20,'z',DX,ly,DZ-19,20)),'steel',K,1,[(4,4.2,(0,0,-14)),(4.2,4.4,(0,70,0)),*ru])
    return P
STEPS=['把车架起来，松开轮子轴上的轴环，六个轮子往外抽', '每个转向头松开三四颗穿梁的螺母，电机、轴承、腿整个头往外拿', '先松两颗螺丝取下相机立柱，再松顶盖四颗螺丝，顶盖往前滑出来', '电池、电脑、驱动器依次从上面拿出来', '松开拉杆两头，拉杆、平衡杆和轴承往上拿', '抽出关节轴，前面的斜梁往前下方拿开', '整个主摇臂从大钢轴上往外滑出来', '拆主转轴座板，车身上下两圈分开；转向头里往上提出电机，往下抽出腿', '全部散开：先抽螺丝，再分开板子；面板从槽里退出来']
