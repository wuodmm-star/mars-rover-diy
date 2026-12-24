"""从图里取每个零件的重量、重心、转动惯量，和各根梁的位置、截面 -> 车数据.json（给 整车.py 用，单位 米 公斤 牛）"""
import importlib.util,numpy as np,json,os
from scipy import ndimage as nd,sparse as sp
from scipy.sparse.linalg import spsolve
H=os.path.dirname(os.path.abspath(__file__));U=os.path.join(H,'..')
s=importlib.util.spec_from_file_location('b',os.path.join(U,'大车.py'));b=importlib.util.module_from_spec(s);s.loader.exec_module(b);P=b.parts()[0];Z=np.load(os.path.join(U,'拆解缓存.npz'))
# 密度 克/立方厘米；整件重量已知或查表的直接写公斤（W）
RHO=dict(alu=2.7,steel=7.85,blue=7.3,orange=.75,teal=1.2,black=1.2,pcb=1.5,red=1.2,rubber=1.1)
AL={'head','arm','armi','armp'}                # 图上颜色是钢，其实是铝板
KG=dict(batt=13.,pc=.8,ebox=2.4,eboxl=.5,gland=.25,drv=2.5,smotor=2.,cam=.25,strap=.05,coup=.25,tyre=3.,rim=1.6,hub=4.2,estop=.08)     # 电机、轮子是估的，样品到了称
BEAM={'beamb','beamr','leg','shaft40','bar','shaft25'}      # 这些当会弯的梁单独算
def lump(sel,sd):
    M=0;C=np.zeros(3);J=np.zeros((3,3))
    for i,p in enumerate(P):
        if not sel(p): continue
        t=Z[str(i)].astype('f8')/1000
        if sd<0: t=t*[1,-1,1]
        a,B,c=t[:,0],t[:,1],t[:,2];v=np.einsum('ij,ij->i',a,np.cross(B,c))/6;V=v.sum()
        rho=(2.7 if p[1] in AL else RHO.get(p[3],None) or RHO[p[2]])*1000;m=KG.get(p[1],rho*abs(V))
        S=a+B+c;cm=(v[:,None]*S/4).sum(0)/V
        Q=np.einsum('i,ij,ik->jk',v/20,S,S)+sum(np.einsum('i,ij,ik->jk',v/20,q,q) for q in(a,B,c));Q=Q/V*m
        M+=m;C+=m*cm;J+=Q
    C/=M;Q=J-M*np.outer(C,C);I=np.trace(Q)*np.eye(3)-Q
    return dict(m=round(M,3),c=[round(float(x),5) for x in C],I=[[round(float(x),6) for x in r] for r in I])
WH={'tyre','rim','lug'};D={'lumps':{}}
def g(name,grp,kinds=None,no=(),mid=None):
    for sd,t in((1,'L'),(-1,'R')):
        D['lumps'][name+t]=lump(lambda p:p[4]==grp and p[5]==1 and p[1] not in BEAM and (kinds is None or p[1] in kinds) and p[1] not in no,sd)
HD={'head','b10h','wash','b14s','seat','b5','smotor','b6','mcap','ucp','hall'}
D['lumps']['body']=lump(lambda p:p[4] in('body','pan') and p[1] not in BEAM and False or p[4] in('body','pan') and p[5]==0 and p[1] not in BEAM,1)
D['lumps']['bodyL']=lump(lambda p:p[4] in('body','pan') and p[5]==1,1);D['lumps']['bodyR']=lump(lambda p:p[4] in('body','pan') and p[5]==1,-1)
D['lumps']['wire']=dict(m=3.,c=[-.05,0,.6],I=[[.05,0,0],[0,.05,0],[0,0,.05]])        # 线、接头、保险等，估的
for n,gr in(('f','bogie'),('r','rocker')): g('head_'+n,gr,HD)
g('arm','rocker',{'arm','armi','armp','b10L','n10','ucfl208','b14L','n14','spa','ucfl206','pin','shaft30'})
g('sad','bogie',{'sad','sk'});g('mxp','bogie',{'mxp','b10L','n10','col25'})
for n,gr in(('f','steer_f'),('r','steer_r'),('m','bogie')): g('wheel_'+n,gr,WH);g('hub_'+n,gr,{'hub'})
def ext(k):
    i=[i for i,p in enumerate(P) if p[1]==k][0];V=Z[str(i)].reshape(-1,3);return V.min(0).round(1).tolist(),V.max(0).round(1).tolist()
for k in('beamb','beamr','leg','shaft40','bar','shaft25'): D.setdefault('ext',{})[k]=ext(k)
D['ext']['shaft30']=[(p[4],*[x.round(1).tolist() for x in(Z[str(i)].reshape(-1,3).min(0),Z[str(i)].reshape(-1,3).max(0))]) for i,p in enumerate(P) if p[1]=='shaft30']
i=[i for i,p in enumerate(P) if p[1]=='beamb'][0];V=Z[str(i)].reshape(-1,3);r=b.R2;D['beamb_loc']=[[float(f(((V[:,0]-b.BX)*r+(V[:,2]-b.BZ)*r).round(1))) for f in(min,max)],[float(f((-(V[:,0]-b.BX)*r+(V[:,2]-b.BZ)*r).round(1))) for f in(min,max)]]
D['K']={k:getattr(b,k) for k in('PX','PZ','BX','BZ','DX','DZ','EYE','LY','XF','XR','YS','YR','YW','YWM','R','W','JO','G','BW','PROUD','AX','ZU','ZL','LT','SB','TW','TT','Z1','FBH','RBH')}
# 截面：面积、两向惯性矩、扭转常数（薄膜比拟，封闭的洞里薄膜是平的）
def mask(t,n,web=None):
    a,op,ri,core,w=45,10,4,14,web or t;x=(np.arange(n)+.5)/n*a-a/2;X,Y=np.meshgrid(x,x);p,q=abs(X),abs(Y);h=a/2
    S=((p>h-t)&(q>op/2))|((q>h-t)&(p>op/2))|(abs(p-q)/2**.5<w/2)|(np.maximum(p,q)<core/2);S&=~(np.hypot(X,Y)<ri);return S
def p90(t,h=.25):
    n=int(45/h);S=np.vstack([mask(t,n),mask(t,n)]);y=(np.arange(2*n)+.5)*h-45;x=(np.arange(n)+.5)*h-22.5;X,Y=np.meshgrid(x,y);S&=~((abs(X)<12)&(abs(Y)<20))
    S|=((abs(abs(X)-12-t/2)<t/2)&(abs(Y)<20+t))|((abs(abs(Y)-20-t/2)<t/2)&(abs(X)<12+t));return S,X,Y,h
def torsion(S,h):
    S=np.pad(S,2);lab,k=nd.label(~S);out=lab==lab[0,0];N=S.size;ix=np.arange(N).reshape(S.shape);cond=np.where(S,1.,1e5);f=np.full(S.shape,2.)*h*h        # -div(c grad phi)=2，洞里导通极好=平的
    free=~out;R=[];C=[];V=[];dg=np.zeros(N)
    for ax in(0,1):
        a=ix.take(range(S.shape[ax]-1),ax).ravel();c=ix.take(range(1,S.shape[ax]),ax).ravel();k_=2/(1/cond.ravel()[a]+1/cond.ravel()[c]);R+=[a,c];C+=[c,a];V+=[-k_,-k_];np.add.at(dg,a,k_);np.add.at(dg,c,k_)
    A=sp.csr_matrix((np.r_[np.concatenate(V),dg],(np.r_[np.concatenate(R),np.arange(N)],np.r_[np.concatenate(C),np.arange(N)])),(N,N));fr=np.flatnonzero(free);ph=np.zeros(N);ph[fr]=spsolve(A[fr][:,fr].tocsc(),f.ravel()[fr]);ph=ph.reshape(S.shape)
    gy,gx=np.gradient(ph,h);tau=np.where(nd.binary_erosion(S),np.hypot(gx,gy),0);J=2*ph.sum()*h*h;return J,J/np.percentile(tau[tau>0],99.5)
D['sec']={}
for t in(1.8,2.2,3.):
    S,X,Y,h=p90(t);A=S.sum()*h*h;Iv=(Y**2*S).sum()*h*h;Ih=(X**2*S).sum()*h*h;J,W=torsion(S,h);D['sec'][str(t)]=dict(A=A,Iv=Iv,Ih=Ih,J=J,Wt=W,Wv=Iv/45,Wh=Ih/22.5);print('4590 壁厚',t,{k:round(float(v)) for k,v in D['sec'][str(t)].items()},'每米 %.2f 公斤'%(A*2.7e-3))
json.dump(D,open(os.path.join(H,'车数据.json'),'w',encoding='utf8'),ensure_ascii=False,default=float)
for k,v in D['lumps'].items():
    if k[-1]!='R' or k=='body': print(k,v['m'],v['c'])
print(D['ext'],D['beamb_loc'],{k:v for k,v in D['K'].items()})
