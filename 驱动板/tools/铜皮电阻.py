# 铜皮电阻：0.1 mm 网格，外层 1oz 0.5 mΩ/□，内层 0.5oz 1.0 mΩ/□，过孔 25um 壁厚。纯 numpy 共轭梯度
import json,numpy as np,sys
from PIL import Image,ImageDraw
D=json.load(open('cur.json'));h=.1;X0,Y0=97,104;NX,NY=430,500;K=4
RS={'F':.5e-3,'I':1e-3,'J':1e-3,'B':.5e-3};L='FIJB'
def mask(polys):
    m=Image.new('L',(NX,NY),0)
    for p in polys:
        t=Image.new('L',(NX,NY),0);d=ImageDraw.Draw(t);f=lambda r:[((x-X0)/h-.5,(y-Y0)/h-.5) for x,y in r]
        d.polygon(f(p[0]),fill=1)
        for q in p[1:]: d.polygon(f(q),fill=0)
        m=Image.fromarray(np.maximum(np.array(m),np.array(t)))
    return np.array(m)>0
def solve(net,src,dst,I=7.4):
    d=D[net];M=np.stack([mask(d['poly'].get(l,[])) for l in L]);idx=-np.ones(M.shape,int);idx[M]=np.arange(M.sum());n=M.sum()
    A=[];B=[];G=[];W=[]
    for k,l in enumerate(L):
        for ax in(0,1):
            a=idx[k][:-1] if ax==0 else idx[k][:,:-1];b=idx[k][1:] if ax==0 else idx[k][:,1:];ok=(a>=0)&(b>=0)
            A.append(a[ok]);B.append(b[ok]);G.append(np.full(ok.sum(),1/RS[l]))
    V=[(x,y,dr) for x,y,dr in d['vias']]+[(p[2],p[3],1.0) for p in d['pads'] if p[6]=='T']
    for x,y,dr in V:
        i,j=int((x-X0)/h),int((y-Y0)/h);R=1.7e-5*.5/(np.pi*dr*.025)      # 每段 0.5 mm
        r=max(1,int(dr/2/h));ks=[k for k in range(4) if idx[k][j,i]>=0]
        for a,b in zip(ks,ks[1:]):
            A.append([idx[a][j,i]]);B.append([idx[b][j,i]]);G.append([1/(R*(b-a))])
    A,B,G=map(np.concatenate,(A,B,G));A=A.astype(int);B=B.astype(int)
    def cells(names):
        s=set()
        for p in d['pads']:
            if p[0] in names and (len(names)==1 or True):
                for k,l in enumerate(L):
                    if p[6]=='T' or p[6]==l:
                        i0,i1=int((p[2]-p[4]/2-X0)/h),int((p[2]+p[4]/2-X0)/h);j0,j1=int((p[3]-p[5]/2-Y0)/h),int((p[3]+p[5]/2-Y0)/h);q=idx[k][j0:j1,i0:i1];s|=set(q[q>=0].tolist())
        return np.array(sorted(s))
    s,t=cells([src]),cells([dst]);fx=np.zeros(n,bool);fx[s]=fx[t]=True;v=np.zeros(n);v[s]=1
    diag=np.bincount(A,G,n)+np.bincount(B,G,n);diag[diag==0]=1
    def mul(x): f=G*(x[A]-x[B]);return np.bincount(A,f,n)-np.bincount(B,f,n)
    r=-mul(v);r[fx]=0;z=r/diag;p=z.copy();rz=r@z;r0=rz
    for it in range(6000):
        q=mul(p);q[fx]=0;a=rz/(p@q);v+=a*p;r-=a*q;z=r/diag;z2=r@z
        if z2<1e-12*r0: break
        p=z+z2/rz*p;rz=z2
    cur=mul(v)[s].sum();R=1/cur;f=np.abs(G*(v[A]-v[B]))*R*I;nl=sum(int(M[k].sum()>0) for k in range(4))
    edge=f.copy();m=G<1e4;j=np.quantile(edge[m],.999)/h if m.any() else 0        # A/mm
    loc=np.argmax(np.where(m,edge,0));kk,jj,ii=np.argwhere(idx==A[loc])[0]
    vi=f[-len([1 for x in f[ -len(V)*3:]]):]
    print(f"{net[1:]:4s} {src}->{dst}: {R*1e3:5.2f} mΩ  {I} A 时发热 {I*I*R:4.2f} W  最密处 {j:4.1f} A/mm 在 {L[kk]} ({ii*h+X0-100:.1f},{jj*h+Y0-150:.1f}) 迭代{it}",flush=True)
J=[('/VM','W3','Q1'),('/VM','W3','Q7'),('/M1A','W1','Q2'),('/M1B','W2','Q4'),('/M2A','W5','Q6'),('/M2B','W6','Q8'),('/SP1','Q2','R1'),('/SP1','Q4','R1'),('/SP2','Q8','R8'),('/SP2','Q6','R8'),('/GND','R1','W4'),('/GND','R8','W4')]
k=int(sys.argv[1]);[solve(*q) for q in J[k::3]]
