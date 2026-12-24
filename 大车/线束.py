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
# '=' 开头：在型材槽里，外面扣封槽条。梁上不钻孔。DB/DT=斜梁下面/上面那条槽里线的高度
DB,DT=-124,-50
FB=[('bogie',[J(158,-78,262)]),('~bogie',[J(145,-56,257),J(132,-28,254),J(130,14,YA),J(110,60,YA),J(68,87,YA)]),('rocker',[J(22,82,YA),J(6,100,251)])]
FT=[('~rocker',[J(1,115,250),(90,243,577),(83,229,583),(83,211,583),(90,193,577),(92,174,576)])]
O4=dict(h=(-4.3,3),m=(4.3,3),s=(3,-4),a=(-3,-4))      # 几根线在套管里怎么挨着
def leg(x): return [('steer',[(x,337,203),(x,338,232),(x,350,262),(x,356.5,296),(x,356.8,334),(x,356.5,372)]),('~steer',[(x,352,398),(x,330,414),(x,307,440),(x,305,474)])]
def hubf(): return leg(597)+[('bogie',[(597,317.5,508),(597,317.5,550),(595,313,600),(588,306,645)]),('=bogie',[(587,303.2,672),(581.7,YR,684.7),(569,YR,690),(556.3,YR,684.7),J(390,DB),J(350,DB),J(280,DB),J(236,DB),J(222,-128)]),('bogie',[J(210,-139,301.5),J(199,-143,288),J(188,-131,267),J(174,-106,264)])]+lay(FB+FT,*O4['h'])
def hubm(): return [('bogie',[(0,266,203),(0,246,205),J(MA+14,-62,236),J(MA+34,-46,238),J(MA+54,-32,254),J(MA+70,-29,276),J(MA+84,-33,296)]),('=bogie',[J(MA+100,-43),J(MA+118,DT),J(-200,DT),J(-172,DT),J(-158,-44)]),('bogie',[J(-147,-36,301.5)]),('~bogie',[J(-138,-28,288),J(-133,-12,270),J(-130,12,259),J(-126,42,257),J(-106,72,257),J(-74,82,257)]),('rocker',[J(-36,70,259),J(-18,94,258)]),('~rocker',[J(-8,112,257)])]
MA=b.MA
def hubr(): return leg(-597)+[('rocker',[(-597,317.5,508),(-597,317.5,545),(-597,310,590)]),('=rocker',[(-597,303.2,622),(-592,YR,638),(-580,YR,643),(-560,YR,643),(-300,YR,643),(-172,YR,643),(-160,YR,641)]),('rocker',[(-147,302,631)]),('~rocker',[(-138,293,618),(-134,270,610),(-132,243,620),(-130,214,655),(-130,192,668),(-130,174,668)])]
# 转向线、传感器线：盖子里面往下，穿过电机座的斜孔，进梁顶上那条槽，外面一点不露
def late(k): X=lay(FB+FT,*O4[k])[1:];return [(X[0][0],X[0][1][3:])]+X[1:]
def stf(): return [('bogie',[(461,337,762),(461.5,330,755),(465,326,748.5),(471,322,739),(472,313,727.5)]),('=bogie',[J(373,-36,306),J(360,-42,304.6),J(340,DT,305.4),J(280,DT,305.4),J(210,DT,305.4),J(196,-46,304.8)]),('bogie',[J(184,-37,303),J(171,-29,291),J(157,-22,273),J(144,-15,255)])]+late('s')
RTT=lambda x,y:[('~rocker',[(-139+x,296+y,739),(-135+x,274,747),(-132+x,246,739),(-130+x,215,702),(-130+x,192,677),(-130+x,174,677)])]
def str_(): return [('rocker',[(-461,337,762),(-461.5,331,756),(-465,326.8,749),(-471,322,739),(-470,313,730)]),('=rocker',[(-461,306,729.5),(-450,304.4,725.5),(-434,305.4,717),(-300,305.4,717),(-174,305.4,717),(-162,304.7,719.5)]),('rocker',[(-149,303.5,728)])]+RTT(-3,1)
sen=lambda m:[(m*597,343.7,662),(m*597,343.7,690),(m*597,343.6,712),(m*596.6,343.6,729),(m*592,343,740),(m*582,340.5,744.3),(m*571,338,744),(m*560,337,743.7),(m*546,327,744.5),(m*530,322,746),(m*500,322,747)]
def snf(): return [('bogie',sen(1)+[(485,325.8,748),(478.2,321.8,737),(478,311.5,728.5)]),('=bogie',[J(381,-38.5,302.5),J(368,-47,300.4),J(345,DT,299.8),J(280,DT,299.8),J(210,DT,299.8),J(196,-48,300.2)]),('bogie',[J(184,-39,298.6),J(170,-36,285),J(156,-32,268),J(145,-23,261)])]+late('a')
def snr(): return [('rocker',sen(-1)+[(-485,325.8,748),(-478.2,321.8,737),(-478,313,728.5)]),('=rocker',[(-474,305.5,727.5),(-464,300.8,721),(-448,299.8,717),(-300,299.8,717),(-172,299.8,717),(-158,300.3,720)]),('rocker',[(-146,299,729)])]+RTT(3,-3)
# 绕到防水盒后面进接头：粗的电机线进里面那个（弯得大），细线进外面那个
GLM=[(-240,122,571),(-248,100,559),(-234,79,552),(-206,67,550),(-180,66,550),(-150,66,550)];GLS=[(-212,137,560),(-217,123,553),(-202,112,550),(-180,110,550),(-150,110,550)]
inn=lambda x,z,y0,m=0:[('body',[(79,158,575),(55,152,574),(10,152,y0),(-40,152,y0),(-95,152,y0),(-160,151,y0),(-205,143,y0-4)][:7 if m else 6]+(GLM if m else GLS) if x>-30 else [(-130,161,662),(-137,154,638),(-168,150,612),(-206,142,588)][:4 if m else 3]+(GLM if m else GLS))]
# 编号 名字 颜色 半径 芯线 从哪 到哪 每边几根/单根 路径 附加长度(插头和余量) 走法说明
L=[
('hf','前轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubf()+inn(0,568,580,1),200,'顺着腿的里侧往上 → 按进斜梁底面的槽里，外面扣封槽条 → 关节前面出来，弯一小段 → 进车身'),
('hm','中轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubm()+[(f,q[4:]) for f,q in lay(FB+FT,*O4['m'])[-1:]]+inn(0,568,569,1),200,'绕过轮轴夹板的边 → 按进斜梁背面的槽里，外面扣封槽条 → 关节后面出来，弯一小段 → 进车身'),
('hr','后轮电机线',0xe2571e,4,'3 芯 1.5 平方 + 5 芯 0.2 平方，整根外径 8 左右','轮毂电机','驱动器',2,hubr()+inn(-62,570,40,1),200,'顺着腿的里侧往上 → 按进后梁底面的槽里，外面扣封槽条 → 到车身旁边出来，直接进车身'),
('sf','前转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,stf()+inn(0,568,574),150,'电机盖子里面往下 → 穿过打印的电机座 → 按进斜梁背面的槽里，外面扣封槽条 → 和前轮电机线一起过关节'),
('sr','后转向电机线',0x2f6fd0,2.8,'2 芯 1 平方','转向电机','转向驱动',2,str_()+inn(-62,570,20),150,'电机盖子里面往下 → 穿过打印的电机座 → 按进后梁顶面的槽里，外面扣封槽条 → 到车身旁边出来，直接进车身'),
('af','前角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snf()+inn(0,568,564),150,'小板 → 电机座背面的竖槽 → 电机盖子里面 → 和转向电机线一起走'),
('ar','后角度传感器线',0x1f9d57,2.4,'4 芯 0.2 平方，带屏蔽','传感器小板','控制板',2,snr()+inn(-62,570,10),150,'小板 → 电机座背面的竖槽 → 电机盖子里面 → 和转向电机线一起走'),
('bat','电池总线',0xb3121d,5.5,'2 根 25 平方','电池','总开关',1,[('body',[(204,-100,640),(190,-112,656),(150,-120,656),(95,-122,642),(-60,-122,640),(-150,-130,634),(-250,-130,615),(-290,-112,610)])],200,'从防水盒上面走到车尾'),
('pow','进盒电源线',0xb3121d,5.5,'2 根 25 平方','总开关','防水盒里的保险盒',1,[('body',[(-292,-92,600),(-284,-62,586),(-250,-32,564),(-200,-22,551),(-150,-22,550)])],200,'从车尾进防水盒中间的防水接头'),
('pc','盒里的供电',0x8a4fc4,2.6,'轮子驱动器每个 2 根 4 平方，转向驱动和电脑 2 根 1 平方','保险盒','10 个驱动器、电脑',1,[('body',[(-50,-20,560),(-50,-8,567),(-50,8,569),(-50,20,561)])],250,'全在防水盒里，短线直接到'),
('sig','驱动器信号线',0x1f9d57,2.4,'轮子每路 5 芯 0.2 平方；转向每路 3 芯','控制板','10 个驱动器',1,[('body',[(-40,-80,583),(0,-70,586),(36,-60,583),(50,-50,577)])],250,'全在防水盒里，短线直接插'),
('usb','控制板到电脑',0x222831,2.2,'USB 线','控制板','电脑',1,[('body',[(-60,-30,583),(-60,-4,584),(-60,24,575),(-60,40,561)])],150,'全在防水盒里'),
('cam','两个相机的线',0x222831,2.6,'USB 3.0 线，每个相机一根','相机','电脑',2,[('body',[(226,62,905),(214,40,880),(222,14,840),(240,8,790),(247,7,772),(246,8,735),(225,12,680),(150,16,648),(80,18,640),(-20,18,634),(-110,18,632),(-160,19,626),(-200,20,607),(-222,21,582),(-215,22,560),(-190,22,551),(-150,22,550)])],150,'贴相机立柱背面往下 → 顶盖前边的小缺口 → 从电池和防水盒上面过去 → 从后面进盒'),
('stop','急停按钮线',0xb3121d,2.2,'2 芯 0.75 平方','车尾急停按钮','六个轮子驱动器的刹车脚',1,[('body',[(-272,-120,690),(-262,-112,668),(-268,-70,630),(-252,-10,590),(-210,18,556),(-150,22,550)])],250,'从车尾进防水盒中间的防水接头'),
]
LG=6.6
TUBE=[('tl','前腿的黑套管',LG,'外径 13、内径 10',hubf()[:3]),('tk','后腿的黑套管',LG,'外径 13、内径 10',hubr()[:3]),('tb','斜梁关节的黑套管',RB,'外径 21.2、内径 17',FB[1:]+[('~rocker',[J(0,116,249)])]),('tf','前面进车身的黑套管',RF,'外径 25、内径 20',FT)]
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
        intube=[i for i,f in enumerate(T) if f=='~rocker'];w=hits(np.delete(Q,intube,0),[T[i] for i in nb if i not in set(intube)],r,{'gland'}|({'hub'} if id_[0]=='h' else {'hall'} if id_[0]=='a' else set() if id_ in('sf','sr') else {'drv','batt','pc','cam','campost','panb'}))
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
    joint('前面那束过斜梁关节',seg(FB,1),pj,'y',25,'bogie','rocker',RB)
    joint('中轮线过斜梁关节',seg(hubm(),3),pj,'y',25,'bogie','rocker',4)
    joint('前面那束进车身',[FB[-1][1][-1]]+FT[0][1],pr,'y',18,'rocker','body',RF)
    joint('后面那束进车身',[hubr()[4][1][-1]]+hubr()[5][1],pr,'y',18,'rocker','body',4)
    joint('后面转向线进车身',[str_()[2][1][-1]]+str_()[3][1],pr,'y',18,'rocker','body',2.8)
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
    fill=lambda R_,*r:sum(x*x for x in r)/R_**2;print('套管装满多少 %.0f%%'%(100*fill(10,4,4,2.8,2.4)),'| 主转轴到出线口 %.0f 毫米'%math.dist((92,576),(b.PX,b.PZ)))
