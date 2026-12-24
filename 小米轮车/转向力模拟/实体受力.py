"""塑料件的三维受力：切成 2 毫米小方块算。型材当成不动的硬块，只能顶住塑料、不能拉住；螺丝处按压紧算。单位 牛 毫米
用法：python 转向力模拟/实体受力.py 转向座|关节座 [第几种情况 0～5]"""
import numpy as np,json,glob,os,sys,scipy.sparse as sp,scipy.sparse.linalg as sl,time
L=os.path.dirname(os.path.abspath(sys.argv[0]))+'/li/';M=json.load(open('拆解动作.json',encoding='utf8'));Z=np.load('拆解缓存.npz');T={m[0]:Z[str(i)].astype('f8') for i,m in enumerate(M)}
h=2.5;E,nu=1800.,.38
def vox(t,F):      # F: 世界坐标 -> 自己的坐标（每行一个轴）
    t=t@F.T;lo=np.floor(t.min((0,1)))-h;n=np.ceil((t.max((0,1))-lo)/h).astype(int)+1;X=np.zeros((n[0],n[1],n[2]+1),int);cx=lo[0]+(np.arange(n[0])+.5)*h+.013;cy=lo[1]+(np.arange(n[1])+.5)*h+.007
    for a,b,c in t:
        D=(b[0]-a[0])*(c[1]-a[1])-(c[0]-a[0])*(b[1]-a[1])
        if abs(D)<1e-9: continue
        q=np.stack([a,b,c]);i0,i1=np.searchsorted(cx,[q[:,0].min(),q[:,0].max()]);j0,j1=np.searchsorted(cy,[q[:,1].min(),q[:,1].max()])
        if i0==i1 or j0==j1: continue
        x,y=np.meshgrid(cx[i0:i1],cy[j0:j1],indexing='ij');u=((x-a[0])*(c[1]-a[1])-(c[0]-a[0])*(y-a[1]))/D;v=((b[0]-a[0])*(y-a[1])-(x-a[0])*(b[1]-a[1]))/D;ok=(u>=0)&(v>=0)&(u+v<=1);z=a[2]+u*(b[2]-a[2])+v*(c[2]-a[2]);k=np.clip(np.ceil((z-lo[2])/h-.5).astype(int),0,n[2]);I,J=np.nonzero(ok);np.add.at(X,(I+i0,J+j0,k[I,J]),1)
    return np.cumsum(X,2)[:,:,:-1]%2==1,lo
def Ke():      # 八节点方块，加三组内部弯曲（不然薄壁算得太硬）
    D=E/((1+nu)*(1-2*nu))*np.array([[1-nu,nu,nu,0,0,0],[nu,1-nu,nu,0,0,0],[nu,nu,1-nu,0,0,0],[0,0,0,.5-nu,0,0],[0,0,0,0,.5-nu,0],[0,0,0,0,0,.5-nu]]);g=1/3**.5
    C=np.array([(x,y,z) for x in(-1,1) for y in(-1,1) for z in(-1,1)]);K=np.zeros((33,33))
    def B(r):
        dN=np.stack([C[:,i]/8*np.prod([1+C[:,j]*r[j] for j in range(3) if j!=i],0) for i in range(3)],1)*2/h;dN=np.vstack([dN,np.diag([-2*r[i]*2/h for i in range(3)])]);b=np.zeros((6,33))
        for i,(x,y,z) in enumerate(dN): b[:,3*i:3*i+3]=[[x,0,0],[0,y,0],[0,0,z],[y,x,0],[0,z,y],[z,0,x]]
        return b
    for r in C*g: b=B(r);K+=b.T@D@b*(h/2)**3
    A=np.linalg.solve(K[24:,24:],K[24:,:24]);k=K[:24,:24]-K[:24,24:]@A;b0=B(np.zeros(3));return k,D@(b0[:,:24]-b0[:,24:]@A),C
class FE:
    def __init__(s,t,F):
        s.F=F;V,lo=vox(t,F);from scipy.ndimage import label;q,n=label(V)
        if n>1: V=q==1+np.argmax(np.bincount(q[q>0])[1:])
        s.V=V;I=np.argwhere(V);k,s.S,C=Ke();o=((C+1)//2).astype(int);N=np.array(V.shape)+1;g=I[:,None]+o[None];ix=np.ravel_multi_index(g.reshape(-1,3).T,N);u,c=np.unique(ix,return_inverse=True);s.X=np.stack(np.unravel_index(u,N),1)*h+lo;s.c=c.reshape(-1,8);d=(s.c[:,:,None]*3+np.arange(3)).reshape(-1,24);n=3*len(u)
        s.K=sp.coo_matrix((np.tile(k.ravel(),len(I)),(np.repeat(d,24,1).ravel(),np.tile(d,24).ravel())),(n,n)).tocsr();s.d=d;s.P=I*h+lo+h/2;s.n=n
    def solve(s,f,tie,con,kn=3e4):       # tie: [(节点,刚度)] 三个方向都拉住；con: [(节点,方向)] 只能顶
        d0=np.zeros(s.n)
        for i,k in tie: d0[(i[:,None]*3+np.arange(3)).ravel()]+=k
        N=np.concatenate([i for i,_ in con]);ax=np.concatenate([np.full(len(i),a) for i,(a,_) in con]);sg=np.concatenate([np.full(len(i),q) for i,(_,q) in con]);on=np.ones(len(N),bool);u=None
        for it in range(14):
            d=d0.copy();np.add.at(d,N[on]*3+ax[on],kn);A=s.K+sp.diags(d);J=sp.diags(1/A.diagonal());u,info=sl.cg(A,f,x0=u,rtol=1e-4,maxiter=4000,M=J);w=u[N*3+ax]*sg;new=w>0      # 往硬块里钻才顶住
            if (new!=on).sum()<=3: break
            on=new
        g=(u[s.d]@s.S.T);vm=np.sqrt(.5*((g[:,0]-g[:,1])**2+(g[:,1]-g[:,2])**2+(g[:,2]-g[:,0])**2)+3*(g[:,3:]**2).sum(1));return u,vm,[np.linalg.norm((u.reshape(-1,3)[i]*k).sum(0)) for i,k in tie],it
def spread(fe,f,nodes,dr,F):       # 轴承把力 F 压在孔的半边上
    w=np.maximum(0,(fe.X[nodes]-dr)@F[:3]);w/=w.sum();f.reshape(-1,3)[nodes]+=w[:,None]*F
G={os.path.basename(f)[2:-4]:np.load(f) for f in sorted(glob.glob(L+'力_*.npz'))}
def picks(key,cases):
    for c in cases:
        W=np.concatenate([np.concatenate([G[k][key+'左'],G[k][key+'右']*np.array([1,-1,1,-1,1,-1])]) for k in G if k.startswith(c)]);W=np.stack([np.convolve(W[:,i],np.ones(5)/5,'same') for i in range(6)],1)
        q=np.linalg.norm(W[:,3:],axis=1)*1000/80+np.linalg.norm(W[:,:3],axis=1);yield c,W[q.argmax()]
def report(fe,vm,bad):
    ok=~bad;v=vm[ok];i=np.argsort(v)[-1];P=fe.P[ok]@np.linalg.inv(fe.F).T;return '最大 %.0f，前千分之二平均 %.0f 兆帕，在 %s'%(v[i],np.sort(v)[-max(5,len(v)//500):].mean(),np.median(P[np.argsort(v)[-40:]],0).round().tolist())
CASE=['撞8厘米石头 正中','撞8厘米石头 外边沿','撞12厘米石头','掉15厘米台阶','一个轮子撞墙','横着磕石坎']
if len(sys.argv)>2: CASE=[CASE[int(sys.argv[2])]]
if __name__=='__main__':
    t0=time.time();w=sys.argv[1]
    if w=='转向座':
        th=np.radians(8.4);fe=FE(T['f_housing'],np.eye(3));X=fe.X;Y0=208.5;zc=469.5;ex=np.array([0,-np.sin(th),np.cos(th)]);O=np.array([390,Y0,382.6]);rel=X-O;s_=rel@ex;rad=rel-np.outer(s_,ex);r=np.linalg.norm(rad,axis=1);zz=lambda q:(q-170.07)*1.5
        up=np.where((abs(s_-zz(155.0))<4)&(abs(r-16)<1.6))[0];lo=np.where((abs(s_-zz(118.3))<4)&(abs(r-16)<1.6))[0];seat=np.where((abs(s_-zz(120.7))<1.6)&(r>13.5)&(r<16.5))[0]
        ins=lambda a,b:(X[:,0]>a)&(X[:,0]<b);dy=X[:,1]-Y0;dz=X[:,2]-zc;xx=X[:,0]<455;t=1.3;con=[(np.where(xx&(abs(dz+20)<t)&(abs(dy)<20))[0],(2,1)),(np.where(xx&(abs(dz-20)<t)&(abs(dy)<20))[0],(2,-1)),(np.where(xx&(abs(dy-20)<t)&(abs(dz)<20))[0],(1,-1)),(np.where(xx&(abs(dy+20)<t)&(abs(dz)<20))[0],(1,1))]
        # 硬块在哪边：下面(z 往上钻)、上面(往下钻)、外侧(往里钻)、里侧(往外钻)
        rr=np.hypot(X[:,0]-441,dz);s1=[np.where((rr<8.5)&(abs(dy-k*20)<t))[0] for k in(1,-1)];e1=np.where((np.hypot(dy,dz)<10)&(abs(X[:,0]-454.5)<t))[0];tie=[(i,4e4/len(i)) for i in(*s1,e1)]
        bad=np.zeros(len(fe.P),bool)
        for q in(up,lo): bad|=np.isin(fe.c,q).any(1)
        P=fe.P;bad|=(np.hypot(P[:,0]-441,P[:,2]-zc)<9)|((np.hypot(P[:,1]-Y0,P[:,2]-zc)<9)&(P[:,0]>453))
        print('方块',len(fe.P),'节点',len(up),len(lo),len(seat),[len(i) for i,_ in con],[len(i) for i in(*s1,e1)])
        for c,W in picks('转向前',CASE):
            Fo=W[:3];pu=O+ex*zz(155.0);pl=O+ex*zz(118.3);Mo=W[3:]*1000+np.cross(np.array([390,217.5,350])-pl,Fo);Mo=Mo-ex*(Mo@ex);d=pu-pl;a=Fo@ex;Fu=np.cross(Mo,d)/(d@d);Fl=Fo-ex*a-Fu;f=np.zeros(fe.n)
            spread(fe,f,up,pu,Fu);spread(fe,f,lo,pl,Fl);f.reshape(-1,3)[seat if a>0 else up]+=ex*a/len(seat if a>0 else up)
            u,vm,tf,it=fe.solve(f,tie,con);print(c,'上轴承 %.0f 下轴承 %.0f 牛 |'%(np.linalg.norm(Fu),np.linalg.norm(Fl)),report(fe,vm,bad),'| 螺丝处要抓住',[round(float(q)) for q in tf],'牛 | 最大变形 %.1f 毫米'%np.abs(u).max(),it,round(time.time()-t0),flush=True)
    else:
        r2=.5**.5;F=np.array([[r2,0,r2],[0,1,0],[-r2,0,r2]]);O=F@np.array([88.45,208.5,366.0]);fe=FE(T['bblock'],F);X=fe.X-O;zb=-51.;t=1.3;xx=abs(X[:,0])<46;dy=X[:,1];dz=X[:,2]-zb
        con=[(np.where((abs(dz+20)<t)&(abs(dy)<20))[0],(2,1)),(np.where((abs(dz-20)<t)&(abs(dy)<20))[0],(2,-1)),(np.where((abs(dy-20)<t)&(abs(dz)<20))[0],(1,-1)),(np.where((abs(dy+20)<t)&(abs(dz)<20))[0],(1,1))]
        s1=[np.where((np.hypot(X[:,0]-k*30,dy)<8.5)&(abs(dz+20)<t))[0] for k in(1,-1)];tie=[(i,4e4/len(i)) for i in s1];r=np.hypot(X[:,0],X[:,2]);bo=[np.where((abs(r-16)<1.6)&(abs(dy-k*15.5)<4))[0] for k in(1,-1)];P=fe.P-O;bad=np.zeros(len(P),bool)
        for q in bo: bad|=np.isin(fe.c,q).any(1)
        for k in(1,-1): bad|=(np.hypot(P[:,0]-k*30,P[:,1])<9)&(P[:,2]<-68)
        print('方块',len(P),[len(i) for i in bo],[len(i) for i,_ in con],[len(i) for i in s1])
        for c,W in picks('关节',CASE):
            Fo=-F@W[:3];Mo=-F@W[3:]*1000+np.cross(F@np.array([94.8,217.5,359.7])-O,Fo);Mo[1]=0;f=np.zeros(fe.n)
            for i,k in zip(bo,(1,-1)):
                p=np.array([0,k*15.5,0.]);Fb=Fo/2+np.cross(Mo,p)/(2*15.5**2);Fr=Fb*np.array([1,0,1]);spread(fe,f,i,O+p,Fr);f.reshape(-1,3)[i,1]+=Fo[1]/2/len(i)
            u,vm,tf,it=fe.solve(f,tie,con);print(c,report(fe,vm,bad),'| 螺丝处要抓住',[round(float(q)) for q in tf],'牛 | 最大变形 %.1f 毫米'%np.abs(u).max(),it,round(time.time()-t0),flush=True)
