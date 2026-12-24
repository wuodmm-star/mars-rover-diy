"""拆解全过程有没有零件互相穿过：每件取内部的点(3 毫米一格)，每 0.05 步挪一次，看点有没有跑进别的零件里"""
import importlib.util,os,sys,numpy as np,concurrent.futures as cf
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
Z=np.load('拆解缓存.npz');import json;PI=[tuple(p) for p in json.load(open('拆解动作.json',encoding='utf8'))];P=PI;TR=[Z[str(i)].astype('f8') for i in range(len(P))]
# 只存在一件的放中间；左右各一的只查左边
def inside(T,Q):                       # 点在不在网格里：沿 (0.013,0.007,1) 射线数交点
    if not len(Q): return np.zeros(0,bool)
    lo,hi=T.min((0,1)),T.max((0,1));ok=np.all((Q>lo)&(Q<hi),1);r=np.zeros(len(Q),bool);q=Q[ok]
    if not len(q): return r
    s=np.array([.013,.007]);A=T[:,:,:2]-T[:,:,2:]*s;q2=q[:,:2]-q[:,2:]*s;c=np.zeros(len(q),int);a,b,d=A[:,0],A[:,1],A[:,2];D=(b[:,0]-a[:,0])*(d[:,1]-a[:,1])-(d[:,0]-a[:,0])*(b[:,1]-a[:,1])
    for k in range(0,len(q),2000):
        w=q2[k:k+2000,None,:];u=((w[...,0]-a[:,0])*(d[:,1]-a[:,1])-(d[:,0]-a[:,0])*(w[...,1]-a[:,1]))/np.where(abs(D)<1e-12,np.inf,D);v=((b[:,0]-a[:,0])*(w[...,1]-a[:,1])-(w[...,0]-a[:,0])*(b[:,1]-a[:,1]))/np.where(abs(D)<1e-12,np.inf,D)
        z=T[:,0,2]+u*(T[:,1,2]-T[:,0,2])+v*(T[:,2,2]-T[:,0,2]);c[k:k+2000]=((u>=0)&(v>=0)&(u+v<=1)&(z>q[k:k+2000,2:3])).sum(1)
    r[ok]=c%2==1;return r
def pts(i,g=3.):
    T=TR[i];lo,hi=T.min((0,1)),T.max((0,1));n=np.clip(np.ceil((hi-lo)/g).astype(int),3,26);ax=[lo[k]+(np.arange(n[k])+.5)*(hi[k]-lo[k])/n[k] for k in range(3)];Q=np.stack(np.meshgrid(*ax,indexing='ij'),-1).reshape(-1,3);Q=Q[inside(T,Q)]
    if len(Q)>=40 or g<3: return Q
    q=(T.min(1)+T.max(1))/2;V=np.unique(np.round(T.reshape(-1,3)/6),axis=0)*6;Q=(V[:,None]+np.array([(a,b,c) for a in(-4,-2,0,2,4) for b in(-4,-2,0,2,4) for c in(-4,-2,0,2,4)])[None]).reshape(-1,3);return Q[inside(T,Q)]      # 小零件：在表面附近多取点
def off(i,t): return sum((np.array(v,float)*min(1,max(0,(t-a)/(b-a))) for a,b,v in PI[i][2]),np.zeros(3))
def work(a):
    i,ts=a;Q=pts(i);R=[];lo,hi=Q.min(0),Q.max(0);O=[off(i,t) for t in ts]
    if len(Q)<8: print('点太少',PI[i][0],len(Q),flush=True)
    for j in range(len(PI)):
        if i==j: continue
        T=TR[j];tl,th=T.min((0,1)),T.max((0,1));seen={}
        for t,o in zip(ts,O):
            d=o-off(j,t);k=tuple(np.round(d,1))
            if not any(k): continue        # 相对没动过，和装好时一样；装好的样子由 整车碰撞检查 按体积查
            if k not in seen:
                if np.any(hi+d<=tl) or np.any(lo+d>=th): seen[k]=0
                else:
                    q=Q+d;q=q[np.all((q>tl)&(q<th),1)];seen[k]=0
                    if len(q):
                        a0,a1=q[:,:2].min(0)-12,q[:,:2].max(0)+12;m=np.all((T[:,:,:2].max(1)>=a0)&(T[:,:,:2].min(1)<=a1),1);seen[k]=int(inside(T[m],q).sum()) if m.any() else 0
            if seen[k]: R.append((t,j,seen[k]))
    return i,len(Q),R
if __name__=='__main__':
    ts=[float(x) for x in sys.argv[1].split(',')] if len(sys.argv)>1 else [0]+[round(k*.08+.04,2) for k in range(112)]+[9];L={}
    with cf.ProcessPoolExecutor(5) as e:
        for i,n,R in e.map(work,[(i,ts) for i in range(len(PI))]):
            for t,j,c in R:
                q=L.setdefault((PI[i][0],PI[j][0]),[t,t,0]);q[1]=t;q[2]=max(q[2],c)
    for k,v in sorted(L.items(),key=lambda q:-q[1][2]): print(*k,'从 %.2f 到 %.2f 步，最多 %d 个点'%tuple(v))
    print('查了',len(ts),'个时刻，',len(L),'处穿过')
