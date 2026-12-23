"""大车线束：每根线怎么走、多粗、多长。改路径就改这里。
运行 -> 查碰不碰零件、关节转到头线够不够长、每根多长，写出 线束数据.json（网页和清单用）。坐标和 大车.py 一样；只写左边，右边镜像"""
import importlib.util,os,json,sys,math,numpy as np
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
YR,YS,r2=b.YR,b.YS,b.R2
J=lambda a,c,y=YR:(b.BX+(a-c)*r2,y,b.BZ+(a+c)*r2)      # 斜梁坐标：a 顺着梁往前上，c 垂直梁往后上，原点=关节
TOP,BOT=-50,-124                                        # 斜梁上槽、下槽里的线心
A0=b.LO                                                 # 斜梁下端
# 每段：(固定在哪, [点...])。固定处：body rocker bogie steer；'~' 开头=跨关节的活动段（不固定），'=' 开头=藏在型材槽里
def leg(x,s): return [('steer',[(x,337,203),(x,338,232),(x,352,262),(x,357.5,300),(x,357.5,372)]),('~steer',[(x,342,402),(x,316,414),(x,292,444),(x,298,474),(x,314,490)]),]
def hubf(): return leg(597,1)+[('bogie',[(597,318,500),(592,315,536),(560,309,560),(520,304,582),J(306,-134)]),('=bogie',[J(286,BOT),J(180,BOT)]),('bogie',[J(161,-140,299),J(147,-151,283),J(138,-141,266),J(135,-112,261),J(134,-80,263),J(131,-46,270)]),('~bogie',[J(124,-18,284),J(128,20,293),J(114,64,294),J(82,104,295),J(36,122,297)])]
def hubm(): return [('bogie',[(0,268,203),(0,248,206),(3,238,224),(10,244,248),J(b.MA+60,-38,257),J(A0+92,-37,268),J(A0+103,-36,288)]),('=bogie',[J(A0+118,TOP),J(-130,TOP)]),('~bogie',[J(-114,-30),J(-128,8),(62,YR,418),(54,YR,458),(68,YR,494),(82,302,524),(74,302,551),(54,302,552)])]
def hubr(): return leg(-597,-1)+[('rocker',[(-597,318,500),(-593,315,540),(-568,310,585),(-530,304,622),(-492,YR,638)]),('=rocker',[(-464,YR,643),(-150,YR,643)]),('rocker',[(-128,YR,632),(-98,302,616)])]
def stf(): return [('bogie',[(432,370,745),(418,352,722),(406,326,690),J(276,-36,310),J(262,-41,307)]),('=bogie',[J(244,TOP,306),J(132,TOP,306)]),('~bogie',[J(116,-30,307),J(127,12,307),J(116,64,307),J(85,107,308),J(37,125,305)])]
def str_(): return [('rocker',[(-432,370,745),(-422,350,744),(-406,322,740),(-388,309,729)]),('=rocker',[(-368,306,717),(-100,306,717)]),('rocker',[(-78,306,713),(-63,306,692),(-62,304,650)])]
def snf(): return [('bogie',[(597,344,646),(596,346,638),(560,347,636),(512,348,634),(478,345,642),(456,334,652),J(272,-64,332),J(260,-44,332),J(248,-33,320),J(234,-36,303)]),('=bogie',[J(214,TOP,299),J(132,TOP,299)]),('~bogie',[J(116,-29,300),J(125,14,300.5),J(114,62,301),J(83,104,301),J(36,122,301)])]
def snr(): return [('rocker',[(-597,344,646),(-596,346,638),(-560,347,636),(-512,348,634),(-474,345,644),(-454,334,664),(-442,331,700),(-432,328,728),(-416,316,738),(-398,303,731)]),('=rocker',[(-378,299,717),(-100,299,717)]),('rocker',[(-78,299,713),(-63,299,692),(-62,300,650)])]
FT=[('~rocker',[(0,184,568),(-3,212,555),(-8,250,533),(4,286,524),(34,301,540)])]
REV=lambda S:[(f,q[::-1]) for f,q in S[::-1]]
RT=[('~rocker',[(-62,184,570),(-63,212,558),(-64,262,553),(-67,288,569),(-72,301,604)])]
inn=lambda x,z,y0:[('body',[(x,184,z),(x,162,z),*([(-14,138,572),(-60,118,556)] if x>-30 else [(-70,136,562),(-90,116,545)]),(-116,y0,522)])]
# 编号 名字 颜色 半径 芯线 从哪 到哪 每边几根/单根 路径 附加长度(插头和余量) 走法说明
L=[
('hf','前轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径不超过 8','轮毂电机','驱动器',2,hubf()+REV(FT)+inn(0,568,100),200,'腿里侧往上 → 斜梁下槽 → 关节 → 主摇臂两块板中间 → 转轴正下方进车身'),
('hm','中轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径不超过 8','轮毂电机','驱动器',2,hubm()+REV(FT)+inn(0,568,70),200,'夹板里侧往上 → 斜梁上槽 → 关节 → 主摇臂两块板中间 → 转轴正下方进车身'),
('hr','后轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径不超过 8','轮毂电机','驱动器',2,hubr()+REV(RT)+inn(-62,570,40),200,'腿里侧往上 → 后梁下槽 → 主摇臂两块板中间 → 转轴正下方进车身'),
('sf','前转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,stf()+REV(FT)+inn(0,568,120),150,'盖子尾巴出来 → 斜梁上槽，和传感器线并排'),
('sr','后转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,str_()+REV(RT)+inn(-62,570,20),150,'盖子尾巴出来 → 后梁上槽，和传感器线并排'),
('af','前角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snf()+REV(FT)+inn(0,568,125),150,'绕过转向板边 → 斜梁上槽，不和轮子的线走一起'),
('ar','后角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snr()+REV(RT)+inn(-62,570,10),150,'绕过转向板边 → 后梁上槽，不和轮子的线走一起'),
('bat','电池总线',0xb3121d,5.5,'2 根 25 平方','电池','总开关、急停、保险盒',1,[('body',[(200,-100,634),(196,-108,664),(164,-138,682),(110,-150,650),(10,-150,592),(-120,-150,560),(-280,-140,580),(-296,-110,610)])],200,'贴着右侧面板走到车尾'),
('pow','驱动器供电',0xb3121d,3.2,'每个轮子驱动器 2 根 4 平方；每个转向驱动 2 根 1 平方','保险盒','10 个驱动器',1,[('body',[(-296,-90,600),(-280,-80,560),(-240,-60,530),(-200,0,522)])],150,'保险盒里分 10 路，短线直接到驱动器'),
('pc','电脑供电',0x8a4fc4,2.6,'2 芯 1 平方，经降压模块','保险盒','降压模块、电脑',1,[('body',[(-296,-70,600),(-270,-130,560),(-100,-140,540),(-30,-120,530),(20,-96,520)])],150,'贴右侧走'),
('sig','驱动器信号线',0x1f9d57,2.4,'轮子每路 5 芯 0.2 平方；转向每路 3 芯','控制板','10 个驱动器',1,[('body',[(-130,-100,522),(-140,0,534),(-130,100,522)])],100,'板子上一排插座，短线直接插'),
('usb','控制板到电脑',0x222831,2.2,'USB 线','控制板','电脑',1,[('body',[(-112,-20,524),(-60,-30,560),(-14,-30,540),(2,-30,524)])],100,'直接过去'),
('cam','两个相机的线',0x222831,2.6,'USB 3.0 线，每个相机一根','相机','电脑',2,[('body',[(226,62,905),(214,40,880),(222,14,840),(240,8,790),(247,7,772),(246,8,735),(225,12,680),(150,16,648),(80,18,610),(46,20,556)])],150,'贴相机立柱背面往下 → 顶盖前边的小缺口 → 从电池上面过去'),
('stop','急停按钮线',0xb3121d,2.2,'2 芯 0.75 平方','车尾急停按钮','总接触器',1,[('body',[(-316,-120,690),(-300,-112,670),(-296,-104,625)])],100,'在车尾板背面'),
]
TUBE=[('tf','前面那根波纹管',14.2,'外径 28.5、内径 23',FT),('tr','后面那根波纹管',10.6,'外径 21.2、内径 17',RT)]
def smooth(P,n=10):      # 顺滑曲线
    P=np.array(P,float);keep=[0]+[i for i in range(1,len(P)) if np.linalg.norm(P[i]-P[i-1])>.5];P=P[keep];Q=np.vstack([2*P[0]-P[1],P,2*P[-1]-P[-2]]);O=[]
    for i in range(1,len(Q)-2):
        p0,p1,p2,p3=Q[i-1:i+3];t0=0;t1=t0+np.linalg.norm(p1-p0)**.5;t2=t1+np.linalg.norm(p2-p1)**.5;t3=t2+np.linalg.norm(p3-p2)**.5
        for t in np.linspace(t1,t2,n,endpoint=False):
            a1=(t1-t)/(t1-t0)*p0+(t-t0)/(t1-t0)*p1;a2=(t2-t)/(t2-t1)*p1+(t-t1)/(t2-t1)*p2;a3=(t3-t)/(t3-t2)*p2+(t-t2)/(t3-t2)*p3
            b1=(t2-t)/(t2-t0)*a1+(t-t0)/(t2-t0)*a2;b2=(t3-t)/(t3-t1)*a2+(t-t1)/(t3-t1)*a3;O.append((t2-t)/(t2-t1)*b1+(t-t1)/(t2-t1)*b2)
    return np.array(O+[P[-1]])
def full(S):             # 整条线的点 + 每点属于哪段
    P=[];T=[]
    for f,q in S:
        for p in q:
            if P and math.dist(P[-1],p)<.5: T[-1]=T[-1] if f[0]!='~' else f;continue
            P.append(p);T.append(f)
    n=10;Q=smooth(P,n);return Q,[T[min(i//n+(1 if i%n else 0),len(T)-1)] for i in range(len(Q))]
LEN=lambda Q:float(np.linalg.norm(np.diff(Q,axis=0),axis=1).sum())
def surf(t,g=2.5):
    a,c,d=t[:,0],t[:,1],t[:,2];A=np.linalg.norm(np.cross(c-a,d-a),axis=1)/2;n=np.maximum(1,np.ceil(A/g**2*1.6)).astype(int);i=np.repeat(np.arange(len(t)),n);r=np.random.default_rng(0);u,v=r.random((2,len(i)));k=u+v>1;u[k],v[k]=1-u[k],1-v[k];return np.r_[a[i]+u[:,None]*(c-a)[i]+v[:,None]*(d-a)[i],t.reshape(-1,3)]
if __name__=='__main__':
    from scipy.spatial import cKDTree
    PT=b.parts()[0];Z=np.load('拆解缓存.npz');K=[]
    for i,p in enumerate(PT): t=Z[str(i)].astype('f8');K.append((p[0],p[1],cKDTree(surf(t)),t.min((0,1)),t.max((0,1))))
    def hits(Q,T,r,skip):      # 刚进槽、出槽的那一小段要从槽口里穿过，不算碰
        W={};G_=Q[[i for i,f in enumerate(T) if f[0]=='=']];near=lambda q:np.linalg.norm(G_-q,axis=1)<22 if len(G_) else [False]
        for n,k,tr,lo,hi in K:
            if k in skip: continue
            m=np.all((Q>lo-r-1)&(Q<hi+r+1),1)
            if not m.any(): continue
            d=tr.query(Q[m])[0]
            for q,f,e in zip(Q[m],[T[i] for i in np.where(m)[0]],d):
                if f[0]=='=' and k in('beamb','beamr','slv'): continue
                if k in('beamb','beamr') and any(near(q)): continue
                if e<r-.6 and e<W.get(n,(99,))[0]: W[n]=(round(float(e),1),[round(float(v)) for v in q],f)
        return W
    print('== 碰到零件的地方（离表面多远 < 线的半径）')
    out=[]
    for id_,nm,col,r,core,a,z,num,S,ex,how in L:
        Q,T=full(S);nb=[i for i,f in enumerate(T)]
        intube=[i for i,f in enumerate(T) if f=='~rocker'];w=hits(np.delete(Q,intube,0),[T[i] for i in nb if i not in set(intube)],r,{'hub'} if id_[0]=='h' else {'hall'} if id_[0]=='a' else {'mcap','seat','smotor'} if id_ in('sf','sr') else {'drv','batt','pc','cam','campost','panb'})
        if w: print(id_,nm,w)
        out.append(dict(id=id_,n=nm,c=col,r=r,core=core,a=a,z=z,num=num,how=how,len=round((LEN(Q)+ex)/50+.49)*50,q=[round(float(v),1) for v in Q[::2].reshape(-1)] if len(Q)%2 else [round(float(v),1) for v in np.vstack([Q[::2],Q[-1:]]).reshape(-1)]))
    for id_,nm,r,sz,S in TUBE:
        Q,T=full(S);w=hits(Q[4:],T[4:],r,set())
        if w: print(id_,nm,w)
        out.append(dict(id=id_,n=nm,c=0x30363f,r=r,core=sz,num=2,len=round(LEN(Q)/10)*10,q=[round(float(v),1) for v in Q.reshape(-1)]))
    SL8=lambda y,d,r: abs(y-YR)+r<=7.2 and d+r<=12.2 and (d-r>=4.9 or abs(y-YR)+r<=4.1)
    print('== 槽里放不放得下、弯得急不急')
    for id_,nm,col,r,core,a,z,num,S,ex,how in L:
        for f,q in S:
            if f[0]!='=': continue
            for x,y,zz in q:
                d=(725-zz if zz>680 else zz-635) if f=='=rocker' else (lambda c:(-42-c if c>-87 else c+132))((zz-b.BZ-(x-b.BX))*r2)
                if not SL8(y,d,r): print(nm,'槽里放不下',round(y-YR,1),round(d,1))
        Q=smooth(sum((q for _,q in S),[]),6)[::3];A=np.linalg.norm(Q[1:-1]-Q[:-2],axis=1);B=np.linalg.norm(Q[2:]-Q[1:-1],axis=1);C=np.linalg.norm(Q[2:]-Q[:-2],axis=1);Rk=A*B*C/(2*np.linalg.norm(np.cross(Q[1:-1]-Q[:-2],Q[2:]-Q[:-2]),axis=1)+1e-6);k=int(Rk.argmin());print(nm,'最急的弯 半径',round(float(Rk[k])),'=',round(float(Rk[k])/2/r,1),'倍线径 在',Q[k+1].round().tolist())
    QF={l[0]:[(q,f) for q,f in zip(*full(l[8])) if f not in('~rocker','body')] for l in L if l[0] in('hf','hm','hr','sf','sr','af','ar')};RR={l[0]:l[3] for l in L}
    for i,u in enumerate(QF):
        for w in list(QF)[i+1:]:
            a_=np.array([q for q,_ in QF[u]]);c_=np.array([q for q,_ in QF[w]]);d,k=cKDTree(c_).query(a_);m=d<RR[u]+RR[w]-1
            m&=np.linalg.norm(a_-QF[u][-1][0],axis=1)>45
            if m.any(): print('两根线叠在一起',u,w,a_[m][0].round().tolist(),d[m].min().round(1))
    # 关节转到头，两头固定点之间拉直要多长，线留了多长
    print('== 关节活动时线够不够')
    def rot(p,c,ax,deg):
        d=math.radians(deg);p=np.array(p,float)-c;C,S_=math.cos(d),math.sin(d);R=np.array([[C,0,S_],[0,1,0],[-S_,0,C]]) if ax=='y' else np.array([[C,-S_,0],[S_,C,0],[0,0,1]]);return R@p+c
    def span(n,S,tag,c,ax,lim,mv):
        i=next(k for k,(f,_) in enumerate(S) if f==tag);P=([S[i-1][1][-1]] if i else [])+S[i][1]+([FT[0][1][-1]] if tag=='~bogie' else []);Q=smooth(P);A,B=np.array(P[0],float),np.array(P[-1],float);A2,B2=(A,B);D=[np.linalg.norm((rot(A,c,ax,g) if mv==0 else A)-(rot(B,c,ax,g) if mv else B)) for g in np.linspace(-lim,lim,41)]
        print(f'{n:10s} 转±{lim} 留了 {LEN(Q):.0f}，最远要 {max(D):.0f}，最近 {min(D):.0f}  多出 {LEN(Q)-max(D):.0f} 毫米',' 不够!' if LEN(Q)-max(D)<12 else '');return round(LEN(Q)-max(D))
    ps,pj,pr=np.array([597,YS,0.]),np.array([b.BX,YR,b.BZ]),np.array([b.PX,YR,b.PZ]);SL={}
    SL['转向']=span('前后轮过转向轴',hubf(),'~steer',ps,'z',60,0)
    for n,S in(('前轮过关节',hubf()),('中轮过关节',hubm()),('转向线过关节',stf()),('传感器过关节',snf())): SL[n]=span(n,S,'~bogie',pj,'y',25,0)
    for n,S in(('前波纹管',FT),('后波纹管',RT)): SL[n]=span(n,S,'~rocker',pr,'y',18,1)
    print('== 关节转到头，线会不会蹭到零件')
    def live(n,S,tag,c,lim,ga,gb,r,ends):
        k=next(k for k,(f,_) in enumerate(S) if f==tag);P=([S[k-1][1][-1]] if k else [])+S[k][1]+([FT[0][1][-1]] if tag=='~bogie' else []);Q=smooth(P);s_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))];s_/=s_[-1];w=s_*s_*(3-2*s_)
        for g in(-lim,-lim/2,0,lim/2,lim):
            # 从 ga 上的固定点到 gb 上的固定点；gb 不动，ga 转 g 度
            X=np.array([(1-a)*rot(q,c,'y',g)+a*q for q,a in zip(Q,w)])
            for n_,kd,tr,lo,hi in K:
                gr=G[n_]
                if gr not in(ga,gb) or kd in ends: continue
                Y=np.array([rot(q,c,'y',-g) for q in X]) if gr==ga else X;d=tr.query(Y)[0];j=int(d.argmin())
                if d[j]<r-.6 and 5<j<len(Y)-5: print(n,'转',g,'碰',n_,round(float(d[j]),1),Y[j].round().tolist())
    G={p[0]:p[4] for p in PT}
    for n,S,r in(('前轮过关节',hubf(),4),('中轮过关节',hubm(),4),('转向线过关节',stf(),2.8),('传感器过关节',snf(),2.4)): live(n,S,'~bogie',pj,25,'bogie','rocker',r,())
    for n,S,r in(('前波纹管',FT,14.2),('后波纹管',RT,10.6)): live(n,S,'~rocker',pr,18,'body','rocker',r,())
    json.dump(dict(L=out,slack=SL),open('线束数据.json','w',encoding='utf8'),ensure_ascii=False)
    print('== 长度');[print(d['n'],d['num'],'根，每根',d['len']) for d in out]
    fill=lambda R_,*r:sum(x*x for x in r)/R_**2;print('波纹管装满多少 前 %.0f%% 后 %.0f%%'%(100*fill(11.5,4,4,2.8,2.4),100*fill(8.5,4,2.8,2.4)),'| 主转轴到出线口 %.0f 毫米'%math.dist((0,568),(b.PX,b.PZ)))
