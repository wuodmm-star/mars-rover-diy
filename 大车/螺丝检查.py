"""每颗螺丝：穿过哪些零件，拧进型材槽的咬多深、顶不顶底，穿孔的露不露出螺母"""
import os;os.chdir(os.path.dirname(os.path.abspath(__file__)))
import importlib.util,numpy as np,re
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b);P=b.parts()[0];Z=np.load('拆解缓存.npz');T=[Z[str(i)].astype('f8') for i in range(len(P))]
R45=np.array([[1,0,1],[0,2**.5,0],[-1,0,1]])/2**.5
def comps(t):
    u,ix=np.unique(np.round(t.reshape(-1,3),2),axis=0,return_inverse=True);f=ix.reshape(-1,3);e=np.r_[f[:,:2],f[:,1:]];l=connected_components(coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),(len(u),)*2),directed=False)[1][f[:,0]];return [t[l==k] for k in range(l.max()+1)]
def cast(o,d,t):
    a,e1,e2=t[:,0],t[:,1]-t[:,0],t[:,2]-t[:,0];h=np.cross(d,e2);det=(e1*h).sum(1);ok=abs(det)>1e-9;inv=np.where(ok,1/np.where(ok,det,1),0);q=o-a;u=(q*h).sum(1)*inv;c=np.cross(q,e1);v=(c@d)*inv;r=(e2*c).sum(1)*inv;return np.sort(r[ok&(u>=0)&(v>=0)&(u+v<=1)])
out={}
for i,p in enumerate(P):
    k=p[1];g=re.match(r'b(\d+)',k)
    if not g: continue
    d=int(g[1]) if g[1]!='1' else 10
    CS=comps(T[i])
    for c in CS:
        V=c.reshape(-1,3);best=None
        for D in(np.eye(3),np.array([[1,0,-1],[1,0,1]])/2**.5):
            for ax in D:
                m0=(V.min(0)+V.max(0))/2;w=(V-m0)@ax;n1=np.cross(ax,[.3,.5,.8]);n1/=np.linalg.norm(n1);n2=np.cross(ax,n1);Q=V@np.c_[n1,n2];ct=(Q.min(0)+Q.max(0))/2;ro=np.hypot(*(Q-ct).T)
                if abs(ro.min()-d/2)<.25 and (best is None or np.ptp(w)>best[0]): best=(np.ptp(w),ax,n1,n2,ct,ro)
        if best is None: out[(k,0,'认不出')]=out.get((k,0,'认不出'),0)+1;continue
        _,ax,n1,n2,ct,ro=best;w=V@ax;sh=ro<d/2+.4;hd=~sh
        if not hd.any(): out[(k,0,'没有头')]=out.get((k,0,'没有头'),0)+1;continue
        tip_hi=w[hd].mean()<w.mean() if 0 else (w[sh].max()-w[hd].max()>w[hd].min()-w[sh].min())
        A=ax if tip_hi else -ax;w=V@A;h0=w[hd].max();L=w[sh].max()-h0
        if L<4: continue
        o0=ct[0]*n1+ct[1]*n2;S=[]
        for j,t,nm in [(j,t,P[j][1]) for j,t in enumerate(T) if j!=i]+[(-1,q_,'垫圈') for q_ in CS if q_ is not c]:
            q=t.reshape(-1,3)
            if np.any(q.min(0)>V.max(0)+2) or np.any(q.max(0)<V.min(0)-2): continue
            H=[]
            for an in np.linspace(0,2*np.pi,17)[:-1]:
                o=o0+(d/2+1.3)*(np.cos(an+.1)*n1+np.sin(an+.1)*n2)+A*(h0-400);h=cast(o,A,t)-400;h=h[np.r_[True,np.diff(h)>1e-3]] if len(h) else h
                H+=[(x,y) for x,y in zip(h[::2],h[1::2]) if y>-.5 and x<L+.5]
            if len(H)>=5:
                for x in sorted(set(round(a) for a,_ in H)):
                    ys=[y for a,y in H if round(a)==x]
                    if len(ys)>=4: S.append((x,round(float(np.median(ys)),1),nm))
        key=(k,round(float(L),1),' '.join(f'{n}[{x}~{y}]' for x,y,n in sorted(S)));out[key]=out.get(key,0)+(2 if p[5]==1 else 1)
bad=[]
for (k,L,S),n in sorted(out.items(),key=str):
    q=[(m[0],float(m[1]),float(m[2])) for m in re.findall(r'(\w+)\[(-?[\d.]+)~([\d.]+)\]',S)];note=''
    if not L: continue
    g=[x for x in q if x[0] in('raily','railx','beamb','bar')];nut=[x for x in q if re.match(r'n\d',x[0])]
    if k=='b8s' and (g or any(x[0]=='sk' for x in q)):
        y0=min([x[1] for x in g] or [max(x[2] for x in q if x[0]=='sk')]);deep=L-y0;lip,bot=(6,12.4) if any(x[0]=='sk' for x in q) else (3.3,8.1);note=f'伸进槽 {deep:.1f}，咬住 {deep-lip:.1f}'
        if deep>bot+.05: note+=' 顶到底!'
        if deep-lip<1.9: note+=' 太短!'
        fr=[x for x in q if x[0] not in('raily','railx','beamb','slv')];z=0
        for x in sorted(fr,key=lambda x:x[1]):
            if x[1]>z+1.2: note+=f' 中间空 {x[1]-z:.1f}!'
            z=max(z,x[2])
        if y0>z+1.2: note+=f' 下面空 {y0-z:.1f}!'
    if nut:
        e=max(x[2] for x in nut);note=f'露出螺母 {L-e:.1f}'+(' 太短!' if L<e+1 else '');z=0
        pv=''
        for x in sorted(q,key=lambda x:x[1]):
            if x[1]>z+1.2 and x[0]!=pv: note+=f' 中间空 {x[1]-z:.1f}!'
            z=max(z,x[2]);pv=x[0]
    if '!' in note: bad.append((k,L,note))
    print(n,k,'杆',L,note,'|',S[:200])
print('有问题的螺丝:',bad or '没有')
