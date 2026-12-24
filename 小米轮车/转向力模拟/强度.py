"""强度：模拟里取出的接头受力 → 每件零件一刀一刀切开算应力。单位 牛 毫米。套在型材外面的塑料件一刀切不准，另用 实体受力.py 算"""
import numpy as np,json,glob,sys,os,warnings;warnings.filterwarnings('ignore')
L=os.path.dirname(os.path.abspath(sys.argv[0]))+'/li/'
M=json.load(open('拆解动作.json',encoding='utf8'));Z=np.load('拆解缓存.npz');T={m[0]:Z[str(i)].astype('f8') for i,m in enumerate(M)}
def cutm(t,n,P):
    d=(t-P)@n+1e-7;up=d>0;m=up.any(1)&~up.all(1);t,d,up=t[m],d[m],up[m]
    if not len(t): return np.zeros((0,2,3)),np.zeros((0,3))
    one=up.sum(1)==1;k=np.where(one,up.argmax(1),(~up).argmax(1));R=np.arange(len(t));a,da=t[R,k],d[R,k];o=[]
    for h in(1,2): b,db=t[R,(k+h)%3],d[R,(k+h)%3];o.append(a+(b-a)*(da/(da-db))[:,None])
    return np.stack(o,1),np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
MS={}
r2=2**.5/2
def sec(names,P,n):
    """在 P 点、法向 n 切一刀：返回 边界点(相对形心,uv) 面积 惯性矩 形心"""
    P=np.array(P,float);n=np.array(n,float);n/=np.linalg.norm(n);u=np.cross([0,1,0],n) if abs(n[1])<.9 else np.array([1.,0,0]);u/=np.linalg.norm(u);v=np.cross(n,u);A=0;S=np.zeros(2);I=np.zeros((2,2));B=[]
    for nm in names:
        s,N=cutm(T[nm],n,P)
        if len(s)==0: continue
        q=np.stack([(s-P)@u,(s-P)@v],2);Nu=np.stack([N@u,N@v],1);d=q[:,1]-q[:,0];sw=(d[:,1]*Nu[:,0]-d[:,0]*Nu[:,1])<0;q[sw]=q[sw][:,::-1]
        a,b=q[:,0],q[:,1];c=a[:,0]*b[:,1]-b[:,0]*a[:,1];A+=c.sum()/2;S+=((a+b)*c[:,None]).sum(0)/6;I[0,0]+=((a[:,0]**2+a[:,0]*b[:,0]+b[:,0]**2)*c).sum()/12;I[1,1]+=((a[:,1]**2+a[:,1]*b[:,1]+b[:,1]**2)*c).sum()/12;I[0,1]+=((a[:,0]*b[:,1]+2*a[:,0]*a[:,1]+2*b[:,0]*b[:,1]+b[:,0]*a[:,1])*c).sum()/24;B.append(a)
    if A<0: A,S,I=-A,-S,-I
    if A<=1: return None
    C=S/A;I[1,0]=I[0,1];I-=A*np.outer(C,C);B=np.concatenate(B)-C;return dict(P=P+C[0]*u+C[1]*v,u=u,v=v,n=n,A=A,I=I,B=B)
def stress(s,O,W):
    """W: N×6 在 O 点的力(牛)和力矩(牛米)"""
    F=W[:,:3];Mo=W[:,3:]*1000+np.cross(np.array(O,float)-s['P'],F);Fn=F@s['n'];Mn=Mo@s['n'];Mu=Mo@s['u'];Mv=Mo@s['v'];k=np.linalg.inv(s['I'])
    # sigma = Fn/A + g·(x,y); ∫σ y = Mu, ∫σ x = -Mv
    g=np.stack([-Mv,Mu],1)@k.T;sg=np.abs(g@s['B'].T).max(1)+np.abs(Fn)/s['A'];J=s['A']**4/(40*(s['I'][0,0]+s['I'][1,1])*1.0);J=max(J,.0);r=np.linalg.norm(s['B'],axis=1).max()
    return sg,np.abs(Mn),np.linalg.norm(F-np.outer(Fn,s['n']),axis=1)/s['A'],J,r
Y0=208.5
SW=(390,217.5,350);RS=(-450,217.5,350);HF=(390,285,127.5);HR=(-450,285,127.5);HM=(0,285,127.5);BG=(88.4,Y0,366);PV=(-15,180,469.5)      # 力取自旧尺寸的模拟，作用点按旧位置
ax=lambda h:Y0+(382.6-h)*.1477      # 转向轴在高 h 处的 y
z=lambda a,b,k=12:np.linspace(a,b,k)
# 名字: (零件, 切面点列, 法向, 受力点, 哪个力, 抗扭模量mm3(None=实心估), 屈服)
al,al5,st,pe=240,110,355,25
q=sec(['top'],(-300,Y0,470),(1,0,0));print('4040 面积 %.0f 惯性矩 %.0f 抗弯 %.0f 每米 %.2f 公斤'%(q['A'],q['I'][0,0],q['I'][0,0]/20,q['A']*2.7e-3))
J=[('前短梁',['ftube'],[(x,Y0,470) for x in z(280,342)],(1,0,0),SW,'转向前',3000,al),
 ('斜梁前半截',['beam'],[(88.4+d*r2+36,Y0,366+d*r2-36) for d in z(48,150)],(1,0,1),SW,'转向前',3000,al),
 ('斜梁后半截',['beam'],[(88.4-d*r2+36,Y0,366-d*r2-36) for d in z(48,130)],(1,0,1),HM,'轮中',3000,al),
 ('后梁',['top'],[(x,Y0,470) for x in z(-402,-60)],(1,0,0),RS,'转向后',3000,al),
 ('大折角板 后面那臂',['rp_o','rp_i'],[(-15-d,Y0,470) for d in z(5,75)],(1,0,0),RS,'转向后',-44,al5),
 ('大折角板 往下那臂',['rp_o','rp_i'],[(-15+d*r2,Y0,469.5-d*r2) for d in z(30,146,20)],(1,0,-1),BG,'关节',-44,al5),
 ('前折角板',['ep_o','ep_i'],[(264+d,Y0,470) for d in z(-35,30)],(1,0,0),SW,'转向前',-44,al5),
 ('主转轴铝管',['tube'],[(-15,y,470) for y in z(172,184)],(0,1,0),PV,'主轴',10560,al),
 ('转向轴',['f_shaft'],[(390,ax(h),h) for h in z(299,345)],(0,0,1),HF,'轮前',1570,st),
 ('轮毂电机的轴',['f_legwaxle'],[(390,y,127.5) for y in z(243,249,4)],(0,1,0),HF,'轮前',700,st),
 ('塑料腿',['f_leg'],[(390,216,h) for h in z(150,264,25)],(0,0,1),HF,'轮前',None,pe),
 ('塑料转向座',['f_housing'],[(390,ax(h),h) for h in z(358,446,30)],(0,0,1),SW,'转向前',20000,pe),
 ('塑料中轮座',['m_mid'],[(5,212,h) for h in z(146,172,10)],(0,0,1),HM,'轮中',None,pe)]
G={}
for f in sorted(glob.glob(L+'力_*_0.npz'))+sorted(glob.glob(L+'力_*_8.npz')):
    n=os.path.basename(f)[2:-4];d=np.load(f);G[n]={k:np.stack([np.convolve(d[k][:,i],np.ones(5)/5,'same') for i in range(6)],1) for k in d}
OUT={};LOC={}
for nm,parts,pts,nn,O,key,Wt,lim in J:
    if key is None: continue
    best={}
    ss=[q for q in (sec(parts,p,nn) for p in pts) if q]
    for n,g in G.items():
        W=np.concatenate([g[key+'左'],g[key+'右']*np.array([1,-1,1,-1,1,-1])]);w=0
        for s in ss:
            sg,Mn,ta,Jp,r=stress(s,O,W);t=Mn/(Wt if Wt and Wt>0 else -Wt*s['A']/2 if Wt else Jp/r)+ta;e=np.sqrt(sg**2+3*t**2).max();
            if e>w: w=e;loc=s['P'].round()
        best[n]=round(w);LOC[(nm,n)]=loc
    OUT[nm]=(lim,best,round(min(s['A'] for s in ss)))
    a={k:round(100*v/lim) for k,v in best.items()};print(nm,'最小面积',OUT[nm][2],'许用',lim,'| 占百分比',a,'| 最弱处',LOC[(nm,'撞8厘米石头 正中_0')].tolist(),LOC[(nm,'横着磕石坎_0')].tolist())
# 轴承座四颗 M6 拉力：板当刚的，四颗按位置分担（不算板子顶住的那一边，偏保守）
BP=np.array([(45,55.5),(-45,55.5),(61.5,-21),(-61.5,-80)],float);A4=np.stack([np.ones(4),BP[:,1],-BP[:,0]]);Pi=np.linalg.pinv(A4)
for tl in('_0','_8'):
    r={}
    for n,g in G.items():
        if not n.endswith(tl): continue
        for sd,k in((1,'主轴左'),(-1,'主轴右')):
            W=g[k];F=W[:,:3];Mo=W[:,3:]*1000+np.cross(np.array([0,sd*(180-131),0.]),F);q=np.stack([np.abs(F[:,1])]*1+[Mo[:,0]*0]*2,1);a=np.stack([F[:,1],Mo[:,0]*-1,Mo[:,2]*-1],1)@Pi.T;r[n]=max(r.get(n,0),round(np.abs(a).max()))
    print('轴承座每颗螺丝拉力 牛',r)
json.dump(OUT,open(L+'out.json','w'),ensure_ascii=False)

# ---- 3030 车身框架：梁单元，惯性力平衡；角码当刚接，只记每个接头受的力矩 ----
E,Gm,A_,I_,Jt,Wb=69000.,26000.,300.,2.7e4,2.5e3,1800.
nod={};EL=[]
def nd(x,y,z_): return nod.setdefault((round(x),round(y),round(z_)),len(nod))
def line(a,b,cuts,tag):
    a,b=np.array(a,float),np.array(b,float);t=sorted({0.,1.,*[c for c in cuts if 0<c<1]});P=[a+(b-a)*q for q in t]
    for u,v in zip(P,P[1:]): EL.append((nd(*u),nd(*v),tag))
XV=(-247.5,-76.5,46.5,217.5)
for sy in(1,-1):
    for h in(322.5,525): line((-247.5,sy*153,h),(217.5,sy*153,h),[(x+247.5)/465 for x in XV]+([(x+247.5)/465 for x in(-202,-128,-60,30)] if h>500 else []),'前后梁')
    for x in XV: line((x,sy*153,322.5),(x,sy*153,525),[(h-322.5)/202.5 for h in(389,417,448.5)],'立柱')
for x,h in((-247.5,322.5),(217.5,322.5),(-247.5,525),(217.5,525),(-202,525),(-128,525),(46.5,417),(217.5,417)): line((x,-153,h),(x,153,h),[.5],'左右梁')
X=np.array(sorted(nod,key=nod.get),float);N=len(X);K=np.zeros((6*N,6*N));KE=[]
for a,b,tag in EL:
    d=X[b]-X[a];l=np.linalg.norm(d);ex=d/l;ey=np.cross([0,0,1.] if abs(ex[2])<.9 else [1.,0,0],ex);ey/=np.linalg.norm(ey);R=np.stack([ex,ey,np.cross(ex,ey)]);k=np.zeros((12,12));a1,b1,c1,d1=12*E*I_/l**3,6*E*I_/l**2,4*E*I_/l,2*E*I_/l
    for i,j,q in((0,6,E*A_/l),(3,9,Gm*Jt/l)): k[i,i]+=q;k[j,j]+=q;k[i,j]-=q;k[j,i]-=q
    for (v,t,g) in((1,5,1),(2,4,-1)):
        w=[v,t,v+6,t+6];k[np.ix_(w,w)]+=np.array([[a1,g*b1,-a1,g*b1],[g*b1,c1,-g*b1,d1],[-a1,-g*b1,a1,-g*b1],[g*b1,d1,-g*b1,c1]])
    Q=np.kron(np.eye(4),R);dof=np.r_[6*a:6*a+6,6*b:6*b+6];K[np.ix_(dof,dof)]+=Q.T@k@Q;KE.append((dof,k@Q,tag))
m=np.full(N,19.5/N);C=(m[:,None]*X).sum(0)/m.sum()
Bm=np.zeros((6*N,6))
for i in range(N): Bm[6*i:6*i+3,:3]=np.eye(3);r=X[i]-C;Bm[6*i:6*i+3,3:]=-np.array([[0,-r[2],r[1]],[r[2],0,-r[0]],[-r[1],r[0],0]]);Bm[6*i+3:6*i+6,3:]=np.eye(3)
Mm=np.repeat(m,6);Mm[np.arange(6*N)%6>2]=0;MB=Mm[:,None]*Bm;MM=Bm.T@MB;Ki=np.linalg.pinv(K+1e-3*MB@MB.T*1e3)
RR={}
for n,g in G.items():
    T_=set()
    for k in('主轴左','主轴右'): q=np.linalg.norm(g[k][:,3:],axis=1)+np.linalg.norm(g[k][:,:3],axis=1)*.1;T_|=set(np.argsort(q)[-3:].tolist())
    s_,mj,be=0,0,{}
    for t in T_:
        f=np.zeros(6*N)
        for sd,k in((1,'主轴左'),(-1,'主轴右')):
            F=g[k][t,:3];P4=np.array([(30,sd*153,525),(-60,sd*153,525),(46.5,sd*153,448.5),(-76.5,sd*153,389)],float);c=P4.mean(0);Mo=g[k][t,3:]*1000+np.cross(np.array([-15,sd*180,469.5])-c,F);r=P4-c;Ir=sum(np.dot(q,q)*np.eye(3)-np.outer(q,q) for q in r);w=np.linalg.solve(Ir,Mo)
            for q,p in zip(r,P4): i=nod[tuple(round(float(q)) for q in p)] if tuple(round(float(q)) for q in p) in nod else nd(*p);f[6*i:6*i+3]+=F/4+np.cross(w,q)
        f=f-MB@np.linalg.solve(MM,Bm.T@f);u=Ki@f
        for dof,kq,tag in KE:
            e=kq@u[dof]
            for j in(0,6):
                M_=np.hypot(e[j+4],e[j+5]);sg=abs(e[j])/A_+(abs(e[j+4])+abs(e[j+5]))/Wb;ta=abs(e[j+3])/600;v=np.sqrt(sg*sg+3*ta*ta);be[tag]=max(be.get(tag,0),round(100*v/110));
                mj=max(mj,np.sqrt(M_**2+e[j+3]**2)/1000)
    RR[n]=(be,'接头力矩 %.0f 牛米'%mj)
for n in RR: print('框架',n,RR[n])
