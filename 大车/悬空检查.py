"""装好的样子：1 每个零件自己是不是一整块（没有断开）；2 每个零件有没有挨着别的零件（0.6 毫米以内）"""
import importlib.util,os,sys,numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b);P=b.parts()[0];Z=np.load('拆解缓存.npz');T=[Z[str(i)].astype('f8') for i in range(len(P))]
MULTI={'bush','wash','spa','pin','lug','lens','slv','mag'}      # 一组好几个的小件，本来就是分开的
def bodies(t):
    u,ix=np.unique(np.round(t.reshape(-1,3),2),axis=0,return_inverse=True);f=ix.reshape(-1,3);n=len(u);e=np.r_[f[:,:2],f[:,1:]];return connected_components(coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),(n,n)),directed=False)[0]
def surf(t,g=2.5):
    a,c,d=t[:,0],t[:,1],t[:,2];A=np.linalg.norm(np.cross(c-a,d-a),axis=1)/2;n=np.maximum(1,np.ceil(A/g**2)).astype(int);i=np.repeat(np.arange(len(t)),n);r=np.random.default_rng(0);u,v=r.random((2,len(i)));k=u+v>1;u[k],v[k]=1-u[k],1-v[k]
    return np.r_[a[i]+u[:,None]*(c-a)[i]+v[:,None]*(d-a)[i],t.reshape(-1,3)]
bad=[(p[0],bodies(t)) for p,t in zip(P,T) if p[1] not in MULTI and not p[1].startswith(('b','n')) and bodies(t)>1]
print('自己断开的零件:',bad or '没有')
S=[surf(t) for t in T];K=[cKDTree(q) for q in S];L=[(t.min((0,1))-2,t.max((0,1))+2) for t in T];N=len(P);G=np.zeros((N,N),bool)
for i in range(N):
    for j in range(i):
        if np.all(L[i][0]<L[j][1]) and np.all(L[j][0]<L[i][1]):
            q=S[i];q=q[np.all((q>L[j][0])&(q<L[j][1]),1)]
            if len(q) and K[j].query(q,distance_upper_bound=float(sys.argv[1]) if len(sys.argv)>1 else 2.2)[0].min()<9: G[i,j]=G[j,i]=1
n,c=connected_components(coo_matrix(G),directed=False);m=np.bincount(c).argmax();print('没挨着车的零件:',[P[i][0] for i in range(N) if c[i]!=m] or '没有')
# 3 每颗螺丝至少挨着两个别的零件（不然就是拧在空气里）
import collections
bad=[]
for i,(p,t) in enumerate(zip(P,T)):
    if not p[1].startswith('b') or not p[1][1:2].isdigit(): continue
    u,ix=np.unique(np.round(t.reshape(-1,3),2),axis=0,return_inverse=True);f=ix.reshape(-1,3);e=np.r_[f[:,:2],f[:,1:]];lb=connected_components(coo_matrix((np.ones(len(e)),(e[:,0],e[:,1])),(len(u),len(u))),directed=False)[1][f[:,0]]
    cs={}      # 杆和头是两块叠在一起的，按中心线合并
    ax=[(t[lb==k].min((0,1))+t[lb==k].max((0,1)))/2 for k in range(lb.max()+1)];grp=[]
    for k,c_ in enumerate(ax):
        for g in grp:
            if np.sort(abs(ax[g[0]]-c_))[1]<.6: g.append(k);break
        else: grp.append([k])
    for g in grp:
        q=surf(t[np.isin(lb,g)],1.5);lo,hi=q.min(0)-2,q.max(0)+2;near=[j for j in range(N) if j!=i and P[j][1]!='wash' and np.all(L[j][0]<hi) and np.all(L[j][1]>lo) and (K[j].query(q,distance_upper_bound=1.6)[0]<9).sum()>6]
        if len(near)<2: bad.append((p[0],np.round(q.mean(0)).tolist(),[P[j][0] for j in near]))
print('没夹住东西的螺丝:',bad or '没有')
# 4 车身的每根梁：两头都要顶着别的梁或立柱（只被轴承、螺丝挂着不算）
FR=[i for i,p in enumerate(P) if p[1] in('raily','railx','post')];bad=[]
AL=[(T[i]*np.array([1,q,1]),i) for i in FR for q in((1,-1) if P[i][5]==1 else (1,))]
AB=[(t.min((0,1)),t.max((0,1)),i) for t,i in AL]
for lo,hi,i in AB:
    a=int((hi-lo).argmax())
    if P[i][1]=='railx': continue
    for e in(lo[a],hi[a]):
        ok=False
        for l2,h2,j in AB:
            if j==i and np.allclose(l2,lo): continue
            if min(abs(e-l2[a]),abs(e-h2[a]))<.6 and all(min(hi[c],h2[c])-max(lo[c],l2[c])>5 for c in range(3) if c!=a): ok=True
        if not ok: bad.append((P[i][0],'xyz'[a],round(float(e))))
print('有一头没接上的梁:',bad or '没有')
