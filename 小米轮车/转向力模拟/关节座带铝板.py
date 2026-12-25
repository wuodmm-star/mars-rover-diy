"""关节座三维受力，把两片铝板帮忙顶着也算进去（轴和铝板当成一个硬块，圆面离铝板 0.3 毫米）。用法：python 转向力模拟/关节座带铝板.py 情况名"""
import sys,re,os,numpy as np,importlib.util,scipy.sparse as sp,scipy.sparse.linalg as sl
RIM,RD,cs=13.133,15.4,sys.argv[1]
src=open('转向力模拟/实体受力.py',encoding='utf8').read().split("if __name__=='__main__':")[0].replace("os.path.dirname(os.path.abspath(sys.argv[0]))","'转向力模拟'").replace("if len(sys.argv)>2: CASE","if 0: CASE");exec(src)
F=np.array([[.5**.5,0,.5**.5],[0,1,0],[-.5**.5,0,.5**.5]]);O=F@np.array([88.45,208.5,366.0]);fe=FE(T['bblock']@F.T-O,np.eye(3));X=fe.X;P=fe.P;r2=.5**.5;F=np.array([[r2,0,r2],[0,1,0],[-r2,0,r2]]);O=F@np.array([88.45,208.5,366.0]);tt=1.3;dy=X[:,1];dz=X[:,2]+51
con=[(np.where((abs(dz+20)<tt)&(abs(dy)<20))[0],2,1),(np.where((abs(dz-20)<tt)&(abs(dy)<20))[0],2,-1),(np.where((abs(dy-20)<tt)&(abs(dz)<20))[0],1,-1),(np.where((abs(dy+20)<tt)&(abs(dz)<20))[0],1,1)]
bx=30;r=np.hypot(X[:,0],X[:,2]);bo=[np.where((abs(r-16)<1.6)&(abs(dy-k*15.5)<4))[0] for k in(1,-1)];s1=[np.where((np.hypot(X[:,0]-k*bx,dy)<8.5)&(abs(dz+20)<tt))[0] for k in(1,-1)]
n0=fe.n;LS=20.;rows=[]        # 每根弹簧：节点, 方向, 刚度, 间隙, 连着硬块吗
R=[]
for i,a,q in con: R+=[(j,q*np.eye(3)[a],3e4,0.,0) for j in i]
for i in bo:
    for j in i: u=np.array([X[j,0],0,X[j,2]])/r[j];R.append((j,-u,2e5/len(i),0.,1))        # 孔壁往里顶到轴承
gap=(20-RIM*1.5) if RIM else 1.1
fc=[np.where((abs(dy-k*(RIM*1.5 if RIM else 18.9))<tt)&(r>17)&(r<RD*1.5))[0] for k in(1,-1)]
for k,i in zip((1,-1),fc): R+=[(j,np.array([0,k*1.,0]),3e4,gap,1) for j in i]
J=np.array([q[0] for q in R]);N=np.array([q[1] for q in R]);kk=np.array([q[2] for q in R]);g=np.array([q[3] for q in R]);rb=np.array([q[4] for q in R]);m=len(R)
Bu=sp.coo_matrix((N.ravel(),(np.repeat(np.arange(m),3),(J[:,None]*3+np.arange(3)).ravel())),(m,n0));Br=-np.hstack([N,np.cross(X[J],N)/LS])*rb[:,None];B=sp.hstack([Bu,sp.csr_matrix(Br)]).tocsr();n=n0+6
d0=np.zeros(n);d0[n0:]=1.
for i in s1: d0[(i[:,None]*3+np.arange(3)).ravel()]+=4e4/len(i)
ax=np.concatenate(bo);Ya=sp.coo_matrix((np.ones(len(ax)),(np.arange(len(ax)),ax*3+1)),(len(ax),n));Ya=Ya.tolil();Ya[:,n0+1]=-1;Ya=Ya.tocsr();K0=sp.block_diag([fe.K,sp.csr_matrix((6,6))]).tocsr()+sp.diags(d0)+Ya.T@Ya*(4e4/len(ax))
bad=np.zeros(len(P),bool)
for q in bo: bad|=np.isin(fe.c,q).any(1)
for k in(1,-1): bad|=(np.hypot(P[:,0]-k*bx,P[:,1])<9)&(P[:,2]<-68)
for c,W in picks('关节',[cs]):
    Fo=-F@W[:3];Mo=-F@W[3:]*1000+np.cross(F@np.array([94.8,217.5,359.7])-O,Fo);Mo[1]=0;fr=np.zeros(n);fr[n0:n0+3]=Fo;fr[n0+3:]=Mo/LS;on=g<=0;u=None
    for it in range(16):
        w_=kk*on;A=K0+B.T@sp.diags(w_)@B;b=fr+B.T@(w_*g);M=sp.diags(1/A.diagonal());u,info=sl.cg(A,b,x0=u,rtol=1e-4,maxiter=6000,M=M);x=B@u;new=x>g
        if (new!=on).sum()<=4: break
        on=new
    U=u[:n0];gg=(U[fe.d]@fe.S.T);vm=np.sqrt(.5*((gg[:,0]-gg[:,1])**2+(gg[:,1]-gg[:,2])**2+(gg[:,2]-gg[:,0])**2)+3*(gg[:,3:]**2).sum(1))
    ff=w_*np.maximum(0,x-g);st=len(con[0][0])+sum(len(q[0]) for q in con[1:]);a=st+len(bo[0]);b_=a+len(bo[1])
    fc2=np.zeros(len(P),bool)
    for q in fc: fc2|=np.isin(fe.c,q).any(1)
    print(c,'轴承',round(ff[st:a].sum()),round(ff[a:b_].sum()),'铝板顶',round(ff[b_:].sum()),'牛 |',report(fe,vm,bad|fc2),'| 歪了 %.1f 度'%np.degrees(np.linalg.norm(u[n0+3:])/LS),it,info)
