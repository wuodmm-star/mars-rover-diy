"""大车线束：每根线怎么走、多粗、多长。改路径就改这里。
运行 -> 查碰不碰零件、关节转到头线够不够长、每根多长，写出 线束数据.json（网页和清单用）。坐标和 大车.py 一样；只写左边，右边镜像"""
import importlib.util,os,json,sys,math,numpy as np
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b)
YR,YS,r2=b.YR,b.YS,b.R2
J=lambda a,c,y=YR:(b.BX+(a-c)*r2,y,b.BZ+(a+c)*r2)      # 斜梁坐标：a 顺着梁往前上，c 垂直梁往后上，原点=关节
RB,RT_,RF=10.6,10.6,12.5                                # 套管半径：梁上那束、后边进车身、前边进车身
def line(P,n=8):
    P=np.array(P,float);Q=np.vstack([2*P[0]-P[1],P,2*P[-1]-P[-2]]);O=[]
    for a in range(1,len(Q)-2):
        p0,p1,p2,p3=Q[a-1:a+3];t0=0;t1=np.linalg.norm(p1-p0)**.5;t2=t1+np.linalg.norm(p2-p1)**.5;t3=t2+np.linalg.norm(p3-p2)**.5
        for t in np.linspace(t1,t2,n,endpoint=False):
            a1=(t1-t)/t1*p0+t/t1*p1;a2=(t2-t)/(t2-t1)*p1+(t-t1)/(t2-t1)*p2;a3=(t3-t)/(t3-t2)*p2+(t-t2)/(t3-t2)*p3;b1=(t2-t)/t2*a1+t/t2*a2;b2=(t3-t)/(t3-t1)*a2+(t-t1)/(t3-t1)*a3;O.append((t2-t)/(t2-t1)*b1+(t-t1)/(t2-t1)*b2)
    return np.array(O+[P[-1]])
def lay(S,u,v):          # 把一束的中心线往旁边挪 (u,v)，得到束里某一根线
    P=[p for _,q in S for p in q];n=4;Q=line(P,n);T=np.gradient(Q,axis=0);T/=np.linalg.norm(T,axis=1)[:,None];N=np.cross(T[0],[0,1.,0]);N/=np.linalg.norm(N);F=[]
    for t in T: N=N-t*(N@t);N/=np.linalg.norm(N);F.append(N.copy())
    F=np.array(F);X=Q+u*np.cross(T,F)+v*F;O=[];c=0
    for f,q in S: O.append((f,[tuple(p) for p in X[c*n:(c+len(q))*n:2]]+([tuple(X[-1])] if c+len(q)==len(P) else [])));c+=len(q)
    return O
# 全部走内侧（朝车身那面），从车外看不到。先定每一束的中心线
YB,YA=269,253                                           # 贴梁内侧、贴摇臂内侧
# '=' 开头：在型材空腔里
FB=[('=bogie',[J(230,-87,309),J(196,-87,309),J(175,-87,303),J(164,-87,290)]),('bogie',[J(161,-86,275)]),('~bogie',[J(156,-79,263),J(144,-60,257),J(132,-28,254),J(130,14,YA),J(110,60,YA),J(68,87,YA)]),('rocker',[J(22,82,YA),J(6,100,251)])]
FT=[('~rocker',[J(1,115,250),(90,243,577),(83,229,583),(83,211,583),(90,193,577),(92,174,576)])]
RB_=[('=rocker',[(-250,309,680),(-210,309,680),(-189,303,680),(-179,290,680)]),('rocker',[(-177,274,680),(-177,260,680)])]
RT=[('~rocker',[(-179,245,686),(-170,233,697),(-150,222,699),(-134,209,687),(-130,192,674),(-130,174,672)])]
O3=dict(h=(0,-2.9),s=(2.4,3.9),a=(-3.1,3.5));O4=dict(h=(-4.3,3),m=(4.3,3),s=(3,-4),a=(-3,-4))      # 几根线在套管里怎么挨着
def leg(x): return [('steer',[(x,337,203),(x,338,232),(x,350,262),(x,356.5,296),(x,356.8,334),(x,356.5,372)]),('~steer',[(x,352,398),(x,330,414),(x,307,440),(x,305,474)])]
def hubf(): return leg(597)+[('bogie',[(597,317.5,508),(597,317.5,550),(596,317,590),(588,314,622),(568,311,643),J(388,-134,309)]),('=bogie',[J(388,-107,308),J(384.5,-92,302),J(371,-82.5,295),J(350,-82,294),J(318,-88,297),J(290,-90,299)])]+lay(FB+FT,*O4['h'])
def hubm(): return [('bogie',[(0,266,203),(0,246,206),(8,234,217),(28,234,230),(48,247,238),J(MA71,-87,266)]),('=bogie',[J(MA71,-87,287),J(MA71+9,-87,301),J(MA71+28,-87,306),J(-178,-87,306),J(-160,-87,300),J(-151,-87,288)]),('bogie',[J(-150,-87,274)]),('~bogie',[J(-146,-80,264),J(-136,-56,259),J(-132,-14,259),J(-125,30,259),J(-98,64,259),J(-64,68,259)]),('rocker',[J(-36,70,259),J(-18,94,258)]),('~rocker',[J(-8,112,257)])]
def hubr(): return leg(-597)+[('rocker',[(-597,317.5,508),(-597,317.5,550),(-597,316,590),(-597,311.5,625)]),('=rocker',[(-597,309.5,660),(-593.5,308,675),(-582,303,684),(-560,298,684),(-532,297,679),(-300,300,677)])]+lay(RB_,*O3['h'])
MA71=b.MA+71
# 转向线、传感器线：盖子里面往下，穿过电机座进梁的空腔，外面一点不露
def stf(): return [('bogie',[(461,337,762),(463,325,752),(474,321.5,747.5),(500,321.5,747.5),(520,323.5,748.5),(531,327,748.8),(539,327.5,745),(541.5,319.3,731.5),(540.5,315,724.5)]),('=bogie',[(533,311.5,713),(515,309,697),J(340,-82,305),J(300,-82,305)])]+lay(FB+FT,*O4['s'])
def str_(): return [('rocker',[(-461,337,762),(-463,325,752),(-474,321.5,747.5),(-492,323,748.5),(-503,327,748.8),(-511.5,327.5,745),(-514,319.3,731.5)]),('=rocker',[(-515.5,312,712),(-515.5,310.5,697),(-509.5,308,686),(-486,306.5,684),(-300,306.5,684)])]+lay(RB_,*O3['s'])
sen=lambda m:[(m*597,343.7,662),(m*597,343.7,690),(m*597,343.6,712),(m*596.6,343.6,729),(m*592,343,740),(m*582,340.5,744.3),(m*571,338,744),(m*561,335.5,744.5)]
def snf(): return [('bogie',sen(1)+[(552,330,746.5),(548,325,742.5),(547.8,317.5,731)]),('=bogie',[(546.5,314.5,718),(532,314,701),J(360,-86,313),J(300,-82,312)])]+lay(FB+FT,*O4['a'])
def snr(): return [('rocker',sen(-1)+[(-546,331,746),(-530,329,747.5),(-521.5,325.5,743.5),(-520,318,731)]),('=rocker',[(-520,314.5,712),(-519,314,697),(-510,313,687),(-490,312.5,684),(-300,312.5,684)])]+lay(RB_,*O3['a'])
inn=lambda x,z,y0:[('body',[(80,155,573),(46,147,566),(-14,138,560),(-60,118,548),(-116,y0,522)] if x>-30 else [(-129,160,660),(-126,146,630),(-122,(130+y0)/2,574),(-118,y0,524)])]
# 编号 名字 颜色 半径 芯线 从哪 到哪 每边几根/单根 路径 附加长度(插头和余量) 走法说明
L=[
('hf','前轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubf()+inn(0,568,100),200,'顺着腿的里侧往上 → 从斜梁底下的孔钻进斜梁，在梁的空腔里走 → 关节前面出来，弯一小段 → 进车身'),
('hm','中轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubm()+[(f,q[4:]) for f,q in lay(FB+FT,*O4['m'])[-1:]]+inn(0,568,70),200,'从斜梁下头的孔钻进空腔 → 关节后面出来，弯一小段 → 进车身'),
('hr','后轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubr()+lay(RT,*O3['h'])+inn(-62,570,40),200,'顺着腿的里侧往上 → 从后梁底下的孔钻进后梁，在空腔里走 → 侧面的孔出来，直接对着车身进去'),
('sf','前转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,stf()+inn(0,568,120),150,'电机盖子里面往下 → 穿过电机座进斜梁空腔 → 和前轮电机线一起走'),
('sr','后转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,str_()+lay(RT,*O3['s'])+inn(-62,570,20),150,'电机盖子里面往下 → 穿过电机座进后梁空腔 → 和后轮电机线一起走'),
('af','前角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snf()+inn(0,568,125),150,'小板 → 电机座背面的竖槽 → 电机盖子里面 → 穿过电机座进梁的空腔'),
('ar','后角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snr()+lay(RT,*O3['a'])+inn(-62,570,10),150,'小板 → 电机座背面的竖槽 → 电机盖子里面 → 穿过电机座进梁的空腔'),
('bat','电池总线',0xb3121d,5.5,'2 根 25 平方','电池','总开关、急停、保险盒',1,[('body',[(200,-100,634),(196,-108,664),(164,-138,682),(110,-150,650),(10,-150,592),(-120,-150,560),(-280,-140,580),(-296,-110,610)])],200,'贴着右侧面板走到车尾'),
('pow','驱动器供电',0xb3121d,3.2,'每个轮子驱动器 2 根 4 平方；每个转向驱动 2 根 1 平方','保险盒','10 个驱动器',1,[('body',[(-296,-90,600),(-280,-80,560),(-240,-60,530),(-200,0,522)])],150,'保险盒里分 10 路，短线直接到驱动器'),
('pc','电脑供电',0x8a4fc4,2.6,'2 芯 1 平方，经降压模块','保险盒','降压模块、电脑',1,[('body',[(-296,-70,600),(-270,-130,560),(-100,-140,540),(-30,-120,530),(20,-96,520)])],150,'贴右侧走'),
('sig','驱动器信号线',0x1f9d57,2.4,'轮子每路 5 芯 0.2 平方；转向每路 3 芯','控制板','10 个驱动器',1,[('body',[(-130,-100,522),(-140,0,534),(-130,100,522)])],100,'板子上一排插座，短线直接插'),
('usb','控制板到电脑',0x222831,2.2,'USB 线','控制板','电脑',1,[('body',[(-112,-20,524),(-60,-30,560),(-14,-30,540),(2,-30,524)])],100,'直接过去'),
('cam','两个相机的线',0x222831,2.6,'USB 3.0 线，每个相机一根','相机','电脑',2,[('body',[(226,62,905),(214,40,880),(222,14,840),(240,8,790),(247,7,772),(246,8,735),(225,12,680),(150,16,648),(80,18,610),(46,20,556)])],150,'贴相机立柱背面往下 → 顶盖前边的小缺口 → 从电池上面过去'),
('stop','急停按钮线',0xb3121d,2.2,'2 芯 0.75 平方','车尾急停按钮','总接触器',1,[('body',[(-316,-120,690),(-300,-112,670),(-296,-104,625)])],100,'在车尾板背面'),
]
LG=6.6
TUBE=[('tl','前腿的黑套管',LG,'外径 13、内径 10',hubf()[:3]),('tk','后腿的黑套管',LG,'外径 13、内径 10',hubr()[:3]),('tb','斜梁关节的黑套管',RB,'外径 21.2、内径 17',FB[1:]+[('~rocker',[J(0,116,249)])]),('tf','前面进车身的黑套管',RF,'外径 25、内径 20',FT),('tr','后面进车身的黑套管',RT_,'外径 21.2、内径 17',[('rocker',[(-177,261,680)])]+RT)]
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
                if e<r-.6 and e<W.get(n,(99,))[0]: W[n]=(round(float(e),1),[round(float(v)) for v in q],f)
        return W
    print('== 碰到零件的地方（离表面多远 < 线的半径）')
    out=[]
    for id_,nm,col,r,core,a,z,num,S,ex,how in L:
        Q,T=full(S);nb=[i for i,f in enumerate(T)]
        intube=[i for i,f in enumerate(T) if f=='~rocker'];w=hits(np.delete(Q,intube,0),[T[i] for i in nb if i not in set(intube)],r,{'hub'} if id_[0]=='h' else {'hall'} if id_[0]=='a' else set() if id_ in('sf','sr') else {'drv','batt','pc','cam','campost','panb'})
        if w: print(id_,nm,w)
        out.append(dict(id=id_,n=nm,c=col,r=r,core=core,a=a,z=z,num=num,how=how,len=round((LEN(Q)+ex)/50+.49)*50,q=[round(float(v),1) for v in Q[::2].reshape(-1)] if len(Q)%2 else [round(float(v),1) for v in np.vstack([Q[::2],Q[-1:]]).reshape(-1)]))
    for id_,nm,r,sz,S in TUBE:
        Q,T=full(S);w=hits(Q[4:],T[4:],r,{'hub'})
        if w: print(id_,nm,w)
        out.append(dict(id=id_,n=nm,c=0x30363f,r=r,core=sz,num=2,len=round(LEN(Q)/10)*10,q=[round(float(v),1) for v in Q.reshape(-1)]))
    print('== 弯得急不急')
    for id_,nm,col,r,core,a,z,num,S,ex,how in L:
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
    ps,pj,pr=np.array([597,YS,0.]),np.array([b.BX,YR,b.BZ]),np.array([b.PX,YR,b.PZ]);SL={};G={p[0]:p[4] for p in PT}
    # P：从跟着 ga 动的固定点，到跟着 gb 的固定点。gb 不动，ga 转 g 度；中间按比例跟着弯
    def joint(n,P,c,ax,lim,ga,gb,r):
        Q=smooth(P);s_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(Q,axis=0),axis=1))];s_/=s_[-1];w=s_*s_*(3-2*s_);D=[];bad={}
        for g in np.linspace(-lim,lim,9):
            R_=np.array([rot(q,c,ax,g) for q in Q]);X=(1-w)[:,None]*R_+w[:,None]*Q;D.append(np.linalg.norm(R_[0]-Q[-1]))
            for n_,kd,tr,lo,hi in K:
                if G[n_] not in(ga,gb): continue
                Y=np.array([rot(q,c,ax,-g) for q in X]) if G[n_]==ga else X
                if np.any(Y.max(0)<lo-r) or np.any(Y.min(0)>hi+r): continue
                d=tr.query(Y)[0][3:-3];k=int(d.argmin())
                if d[k]<r-.6 and d[k]<bad.get(n_,(99,))[0]: bad[n_]=(round(float(d[k]),1),float(g),Y[k+3].round().tolist())
        e=LEN(Q)-max(D);print(f'{n} 转±{lim} 留了 {LEN(Q):.0f}，最远要 {max(D):.0f}  多出 {e:.0f} 毫米','不够!' if e<10 else '太松!' if e>45 else '','会蹭到 %s'%bad if bad else '不蹭');SL[n]=round(e)
    seg=lambda S,k:[S[k-1][1][-1]]+list(S[k][1])+([S[k+1][1][0]] if k+1<len(S) else [])
    joint('前后轮过转向轴',seg(hubf(),1),ps,'z',60,'steer_f','bogie',LG)
    joint('前面那束过斜梁关节',seg(FB,2),pj,'y',25,'bogie','rocker',RB)
    joint('中轮线过斜梁关节',seg(hubm(),3),pj,'y',25,'bogie','rocker',4)
    joint('前面那束进车身',[FB[-1][1][-1]]+FT[0][1],pr,'y',18,'rocker','body',RF)
    joint('后面那束进车身',[RB_[-1][1][-1]]+RT[0][1],pr,'y',18,'rocker','body',RT_)
    # 线扣：梁上的卡在型材槽里，摇臂板上用扎带穿孔，转向板上一颗 M5 压线卡，腿上扎带绕一圈
    CP=[]
    def clip(S,pt,r):
        Q=smooth(sum((q for _,q in S),[]));k=int(np.linalg.norm(Q-np.array(pt),axis=1).argmin());k=min(max(k,1),len(Q)-2);d=Q[k+1]-Q[k-1];d/=np.linalg.norm(d);CP.append([round(float(v),2) for v in (*Q[k],*d,r)])
    clip(FB,J(14,90,YA),RB)
    for m,h in((1,hubf()),(-1,hubr())):
        for q in((m*597,357.5,310),(m*597,357.5,370),(m*597,317.5,530)): clip(h,q,LG)
    clip(hubm(),J(-26,82,259),4)
    json.dump(dict(L=out,clip=CP,slack=SL),open('线束数据.json','w',encoding='utf8'),ensure_ascii=False)
    print('== 长度');[print(d['n'],d['num'],'根，每根',d['len']) for d in out]
    fill=lambda R_,*r:sum(x*x for x in r)/R_**2;print('套管装满多少 前 %.0f%% 后 %.0f%%'%(100*fill(10,4,4,2.8,2.4),100*fill(8.5,4,2.8,2.4)),'| 主转轴到出线口 %.0f 毫米'%math.dist((92,576),(b.PX,b.PZ)))
