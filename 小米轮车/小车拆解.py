"""试画版的拆解：每个零件一步一步怎么拿下来。t=0 装好，t=9 全散开。moves=[(从哪步, 到哪步, (x,y,z))]"""
import importlib.util,re,math,numpy as np,os
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('o','出件.py');o=importlib.util.module_from_spec(s);s.loader.exec_module(o);v=o.v
STEPS=['拔下腿旁边的电机插头，松开轴下面的两颗夹紧螺丝，轮子连着轴往外拔','每个轮角拧下端头一颗、两边各一颗螺丝，整个角顺着梁往外一抽就下来了；中间的轮座只有端头一颗','拧掉小螺丝，腿的后盖和中轮的圆盖往里拿','舵机从转向座上面提出来，抽掉小销子，腿连着转向轴往下拔，轴承压出来','拧下车顶前盖的四颗手拧螺丝，前盖抬一点、往后滑、再拿走（平时修车只做这一步）；平衡杆连着两根拉杆往上拿，再拆后半块顶板','从车里松开主转轴上的两个锁紧环，两边的悬挂再连着主转轴往外抽','悬挂拆开：拧下折角板上的螺丝，两片大板往两边分开，前面的梁和后面的梁就分开了','面板、相机、电脑和电池拿下来','车身框和电路板散开']
R2=math.sqrt(.5);LX=np.array([R2,0,R2]);LZ=np.array([-R2,0,R2]);AX=np.array([R2,0,-R2])      # 斜梁方向、垂直斜梁往上、下折臂方向
H8=lambda n:re.match(r'^(b8_|[frm]_h[es]\d?$)',n)      # M8 的
TD=np.array([0,-math.sin(math.radians(v.TLT)),math.cos(math.radians(v.TLT))]);TY=np.array([0,TD[2],-TD[1]])     # 沿转向轴往上、和它垂直往外
def kind(n):
    q=re.sub(r'_[lr]$','',n);w=re.match(r'^(?:[fr]_leg|m_)(w\w+|hub2)$',q)
    if re.match(r'^[fr]_legslid$',n): return 'slid'
    if re.match(r'^[fr]_legsl\d',n): return 'm3s'
    if re.search(r'[wt]c\d$',n): return 'b35'
    if re.match(r'^[fr]_sv\d',n): return 'm3s'
    if n.endswith('waxle'): return 'axle'
    if H8(n): return 'h25' if n.endswith('he') else 'h16'
    if w:
        w=w[1]
        return 'm3w' if re.match(r'wm\d',w) else 'm3s' if re.match(r'wl\d',w) else dict(wmotor='motor',wshaft='mshaft',wbrg='mbrg',wlid='lid',hub2='hub2',wash='wash',wend='b20')[w]
    if q=='bar': return 'bar'
    q=re.sub(r'^[frm]_','',q)
    for a,k in((r'tcol','ring45'),(r'dcol','ring20'),(r'jcol','jring'),(r'jshim','shim'),(r'fixed','housing'),(r'tslv','sleeve'),(r'rp_','rp'),(r'ep_','ep'),(r'stop','stop'),(r'[bt]l$','long'),(r'v\d$','post'),(r'c\d$','cross'),(r'(jv|jc)\d','j_e'),(r'(rod|ea|eb)-?1$','rod'),(r'rc\d','rc'),(r'post','pp'),(r'pan','pan'),(r'seal','seal'),(r'foam','foam'),(r'th\d','thumb')):
        if re.match(a,q): return k
    return q
def parts():
    P=[];A=lambda n,k,e,m,g,side,mv:P.append((n,k,e,m,g,side,[(a,b,tuple(round(float(x),1) for x in np.array(d,float))) for a,b,d in mv]))
    Y=lambda y:(0,y,0);Z=lambda z:(0,0,z)
    L=[(k,n,e,m) for k,Q in v.groups().items() for n,e,m in v.show(Q)]
    SIDE=(5.4,6,Y(360));FAR={'f':[(6.15,6.8,(270,0,0))],'r':[(6.15,6.8,(-120,0,0))],'m':[(6.15,6.8,(0,0,-190))]};OUT=(1.3,2,Y(200))
    DN={'f':(1.3,1.5,(82,0,0)),'r':(1.3,1.5,(-82,0,0)),'m':(1.3,1.5,-LX*75)};OUT=(1.5,2,Y(200));UP7=(3.55,3.8,TD*70)
    LIFT=lambda up,a=5:[(3,3.05,TD*a),(3.05,3.1,Y(3.7)),(3.1,3.4,Z(up))]      # 从转向座里往上提：先顺着轴提一点，往外让 5 毫米，再直着上
    BG=(6.45,6.8,-LZ*170)                       # 前中梁整个往前下方离开
    def split(e):       # 螺丝和螺母分开；返回 螺丝, 螺母或 None, 往头那边的方向, 杆长
        c=r'cyl\([^()]*(?:\([^()]*\))[^()]*\)';m=re.match(rf'({c}) \| add\(({c})\)(?: \| add\(({c})\))?(.*)$',e,re.S);assert m,e[:200]
        at=lambda s:np.array([float(x) for x in re.search(r'at=\(([^)]*)\)',s)[1].split(',')]);d=at(m[2])-at(m[1]);ln=float(m[1].split(',')[1]);return f'{m[1]} | add({m[2]}){m[4]}',(re.sub(r'^cyl\(([\d.]+), ([\d.]+), axis=(\w), segs=\d+, at=(\([^)]*\))\)$',lambda q:q[0]+f' | cut(cyl(2.25, 20, axis={q[3]}, segs=24, at={q[4]}))',m[3])+m[4]) if m[3] else None,d/np.linalg.norm(d),ln
    BOLT=re.compile(r'^(b_|b8_|bs|bbr|bar_b|ps[lrfbot]\d|th\d)|^[frm]_h[es]\d?$|^(f|r)_leg(sl\d|wc\d|tc\d)|^(f|r)_sv\d|^m_(wc\d|wl\d)')
    top={}
    for g,n,e,m in L+[('bar',n,e,m) for n,e,m in v.linkage(0)]:
        isB=bool(BOLT.match(n));k=kind(n)
        if isB:
            be,ne,d,ln=split(e)
            if k not in('m3s','m3w','m3l','b35','h16','h25','thumb'): k='b%d'%round(ln*v.S)
        w=n[0] if n[:2] in('f_','r_','m_') else ''
        if g in('bogie','rocker') and (w or re.match(r'b_(hc|fc|rc|vf|rv|mid)',n)):       # 车轮角和中轮
            q=w or {'b_hcf':'f','b_hcr':'r','b_fc':'f','b_vf':'f','b_rc':'r','b_rv':'r','b_mi':'m'}[n[:5] if n[2]=='h' else n[:4]];G={'f':'f','r':'r','m':'m'}[q]
            if re.match(r'b_(fc|rc|vf|rv|mid)',n):
                z=re.match(r'b_[fr]v|b_vf|b_rv',n);far=d*(ln+(30 if z else 330))
                A(n,k,be,m,G,1,[(1,1.3,d*(ln+30)),*([] if z else [(1.3,2,d*230)]),SIDE,*FAR[q]]);A(n+'n','n4',ne,m,G,1,[(1,1.3,-d*18),SIDE,*FAR[q]]);continue
            if re.match(r'b_hc',n): A(n,k,be,m,G,1,[OUT,(3,3.4,Z(200)),(3.5,3.8,d*(ln+15)),SIDE,*FAR[q]]);A(n+'n','n4',ne,m,G,1,[OUT,(3,3.4,Z(200)),(3.5,3.8,-d*15),SIDE,*FAR[q]]);continue
            t=n[2:].replace('leg','',1) if q!='m' else n[2:]
            if H8(n): d={'f':d,'r':d*np.array([-1,1,1]),'m':LX*d[0]}[q];A(n,k,be,m,G,1,[(1,1.3,d*(ln+12)),DN[q],OUT,SIDE,*FAR[q]]);continue
            if t=='brg':
                x={'f':v.XF,'r':v.XR}[q];T=lambda e:v.tl(e)+f' | move({x}, {v.YA}, {v.WR})'
                ring=lambda z:T(v.cut(v.cyl(v.BO,v.BWD,'z',0,-65,z),v.cyl(v.AR_,20,'z',0,-65,z)))
                A(n+'a','brg',ring(v.BZ2),m,G,1,[DN[q],OUT,UP7,(3.8,3.85,TD*35),(3.85,3.87,Y(3.5)),(3.87,3.95,Z(55)),SIDE,*FAR[q]]);A(n+'b','brg',ring(v.BZ1),m,G,1,[DN[q],OUT,UP7,(3.8,3.95,TD*-14),SIDE,*FAR[q]]);continue
            if re.match(r'legtc',n[2:]):
                w_=(3.85,4,(d if q=='f' else -d)*(ln+10));A(n,k,be,m,G,1,[DN[q],OUT,w_,SIDE,*FAR[q]]);A(n+'n','n4',ne,m,G,1,[DN[q],OUT,(3.85,4,(d if q=='f' else -d)*-16),SIDE,*FAR[q]]);continue
            if re.match(r'sv\d',n[2:]): A(n,k,be,m,G,1,[DN[q],OUT,(2.7,2.75,TD*12),(2.75,3,Z(100)),(3,3.4,Z(60)),UP7,SIDE,*FAR[q]]);continue
            if k=='b35': d={'f':d,'r':-d,'m':LX*d[0]}[q]
            if k=='b35': A(n,k,be,m,G,1,[(0,.3,d*(ln+18)),DN[q],OUT,SIDE,*FAR[q]]);A(n+'n','n4',ne,m,G,1,[(0,.3,-d*16),DN[q],OUT,SIDE,*FAR[q]]);continue
            mv={'waxle':[(.3,1,Y(200))],'tyre':[(.3,1,Y(200))],'rim':[(.3,1,Y(200))],'wash':[(.05,.3,Y(35)),(.3,1,Y(210))],'wend':[(0,.3,Y(75)),(.3,1,Y(215))],'hub2':[(.3,1,Y(110))],
                'slid':[(2.3,3,Y(-130))],'wlid':[(2.3,3,Y(-130))],'housing':[UP7],'shaft':[],'pin':[(3.45,3.55,TY*45)],'shim':[UP7,(3.8,3.85,TD*35),(3.85,3.87,Y(3.5)),(3.87,3.95,Z(60))],'wbrg':[(3.2,3.5,Y(80))],
                'wmotor':[(3.5,4,Y(-105))],'wshaft':[(3.5,4,Y(-105))],'servo':[*LIFT(125),UP7],'horn':[*LIFT(110),UP7],'coupler':[(3.1,3.2,TD*20),(3.2,3.25,Y(3.7)),(3.25,3.4,Z(85)),UP7]}.get(t,[])
            if k in('m3s','m3l'): mv=[(2,2.3,Y(-22)),(2.3,3,Y(-145))]
            if k=='m3w': mv=[(3.2,3.5,Y(45))]
            A(n,k,be if isB else e,m,G,1,sorted(mv+[DN[q],OUT,SIDE,*FAR[q]],key=lambda q:q[0]));continue
        if g=='rocker':
            if isB:
                a=(6.0,6.2);far=60 if n=='b_pin' else 115
                A(n,k,be,m,g,1,[SIDE,(*a,d*(ln+8)),(6.2,6.45,d*far)]);
                if ne: A(n+'n','n4',ne,m,g,1,[SIDE,(*a,-d*15),(6.2,6.45,-d*80)])
                continue
            if n=='tcol': A(n,k,e,m,g,1,[(5,5.2,Y(-20)),(5.2,5.38,Z(150))]);continue
            mv={'tslv':[(6.0,6.2,Y(-220))],'rp_o':[(6.2,6.45,Y(40))],'rp_i':[(6.2,6.45,Y(-30))],'jshaft':[(6.1,6.4,Y(150))],'jcol0':[(6.0,6.2,Y(185))],'jcol1':[(6.0,6.2,Y(-70))],'stop0':[(6.45,6.8,Y(35))],'stop1':[(6.45,6.8,Y(35))],
                'tube':[(6.45,6.8,Y(-125))],'pclamp':[(6.8,7,Z(70))],'top':[(6.45,6.8,(-60,0,0))],'sealr':[(6.45,6.8,(-60,0,0))],'down':[(6.75,7,AX*45)]}[n]
            A(n,k,e,m,g,1,[SIDE]+mv);continue
        if g=='bogie':
            if isB:
                if 'bb' in n: d=LZ*d[2]
                A(n,k,be,m,g,1,[SIDE,(6,6.2,d*(ln+8)),(6.2,6.45,d*(75 if 'bb' not in n else 20)),BG]);continue
            mv={'ep_o':[(6.2,6.45,Y(45))],'ep_i':[(6.2,6.45,Y(-35))],'ftube':[(6.8,7,(60,0,0))],'sealf':[(6.8,7,(60,0,0))],'bblock':[(6.8,7,-LX*200)],'jshim0':[(6.8,7,-LX*200+Y(25))],'jshim1':[(6.8,7,-LX*200+Y(-25))],'beam':[]}[n]
            A(n,k,e,m,g,1,[SIDE]+mv[:0]+[q for q in mv if q[1]<=6.45]+[BG]+[q for q in mv if q[0]>=6.8]);continue
        if g=='bar':
            up=[(4.2,5,Z(170)),(8.2,9,Z(100))]
            if n=='bar_bc': A(n,k,be,m,g,0,[(4,4.2,d*45)]+up);A(n+'n','n4',ne,m,g,0,[(4,4.2,-d*25)]+up);continue
            if isB: A(n,k,be,m,g,0,[(4,4.2,d*30)]+up);continue
            if k=='rod': top.setdefault(n[-2:] if n[-2]=='-' else n[-1],[]).append(e);continue
            A(n,k,e,m,g,0,up+([(4.6,5,Z(50))] if n=='bar' else []));continue
        # 车身
        sc=lambda c,a=8.3:(a,9,((c[0]+10)*.55,c[1]*.9,c[2]-280))
        if n in('nuc','batt','board','brain','pi') or n[:2]=='rc': m={'nuc':'black','batt':'red'}.get(n,'pcb' if n[:2]!='rc' and n!='pi' else 'red')
        LID=[(4.08,4.12,Z(12)),(4.12,4.25,(-88,0,0)),(4.25,4.5,Z(110)),(4.5,4.7,(330,0,0)),(8.2,9,Z(100))]
        PMV={'l':[(7.3,7.8,Y(130))],'r':[(7.3,7.8,Y(-130))],'f':[(7.3,7.8,(170,0,0))],'b':[(7.3,7.8,(-170,0,0))],'o':[(7.3,7.8,Z(-130)),(8.2,9,Z(-60))]}
        if n[:2]=='ps': A(n,k,be,m,'pan',0,[(4.72,4.8,Z(90)),(4.88,5,(-300,0,0))] if n[2]=='t' else [(7,7.25,d*20)]+PMV[n[2]]);continue
        if n[:2]=='th': A(n,k,be,m,'pan',0,[(4,4.08,Z(25))]+LID);continue
        if isB:
            i=re.match(r'bs(\d)',n);u=[(7,7.3,Z(100))] if i and i[1]=='3' else [(7,7.3,Z(80))] if i and i[1] in '45' else []
            if u: A(n,k,be,m,'body',0,u+[(8.2,9,Z(100)),(8,8.2,Z(0))]);continue
            if i and i[1] in '67': P.append((n,k,be,m,'body',0,[(8,8.1,tuple(float(x) for x in d*45)),('sc',tuple(d*45))]));continue
            A(n,k,be,m,'body',0,[(8,8.3,d*18),('sc',d*18)]) if 0 else P.append((n,k,be,m,'body',0,[(8,8.3,tuple(float(x) for x in d*18)),('sc',tuple(d*18))]));continue
        mv={'camera':[(7,7.3,Z(100)),(8.2,9,Z(100))],'dbase':[(7,7.3,Z(80)),(8.2,9,Z(100))],'dshaft':[(7,7.3,Z(80)),(8.2,9,Z(125))],'dcol':[(6.8,7,Z(-30)),(8.2,9,Z(60))],'nuc':[(7.8,8,Z(100)),(8.2,9,Z(40))],'batt':[(7.6,8,Z(-60)),(8.2,9,Z(-60))],
            'pan_l':PMV['l'],'pan_r':PMV['r'],'pan_f':PMV['f'],'pan_b':PMV['b'],'pan_bot':PMV['o'],'pan_t1':[(4.8,4.88,Z(50)),(4.88,5,(-300,0,0))],'pan_t2':LID,'foam':LID}.get(n)
        G='pan' if k in('pan','foam') else 'body'
        if mv: A(n,k,e,m,G,0,mv)
        else: P.append((n,k,e,m,G,0,[('sc',(0,0,0))]))
    for q,es in top.items(): A('rod'+q,'rod',v.add(*es),'steel','bar',0,[(4.2,5,Z(170)),(4.6,5,Z(100)),(8.2,9,Z(100))])
    return P
def finish(P,T):        # 车身框按离中心多远成比例散开，要先知道每件在哪
    R=[]
    for i,p in enumerate(P):
        V=T[i].reshape(-1,3);c=(V.min(0)+V.max(0))/2;mv=[]
        for q in p[6]:
            if q[0]=='sc': c2=c+np.array(q[1]);mv.append((8.3,9,(round(float((c2[0]+10)*.55),1),round(float(c2[1]*.9),1),round(float(c2[2]-280),1))))
            elif any(q[2]): mv.append(q)
        R.append((*p[:6],mv))
    return R
