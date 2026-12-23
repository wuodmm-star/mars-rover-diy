"""大车开起来的样子：每个关节都真的算，结果给 3D查看/大车运行.html 用。
和 行驶模拟.py 不同的地方：平衡杆、两根拉杆、球头是真的连杆（不是弹簧代替）；转向电机按 10 转/分、7.4 牛米、蜗杆自锁算；
六个轮子的转速、四条腿的角度按转弯半径分配；轮子吃力时让一点速(LEAK)，不然六个轮子会互相顶着使劲。运行：d:/anconda/envs/pytorch/python.exe 运行模拟.py"""
import pybullet as p,numpy as np,math,os,sys,json,base64,importlib.util,time
from concurrent.futures import ProcessPoolExecutor
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('S',os.path.join(H,'行驶模拟.py'));S=importlib.util.module_from_spec(s);s.loader.exec_module(S);v=S.v;DT=S.DT
LINK=(v.PX-v.DX)/1000;LY=v.LY/1000;OFF=(v.YW-v.YS)/1000;LEAK=float(os.environ.get('LEAK','.25'));RATE=10*2*math.pi/60;TMAX=7.4;HZ=30
base_urdf=S.urdf;S.BODY=[b if b[1:]!=(-150,0,790) else (2.,-150,0,790) for b in S.BODY]      # 平衡杆和拉杆的 1.5 公斤单独算
def urdf(extra=0.):
    f=base_urdf(extra);t=open(f).read();L=[S.link('bar',.9,(0,0,0),(.03,2*LY+.03,.03))];J=[S.joint('bar','base','bar',(v.DX/1000,0,v.EYE/1000),'0 0 1')]
    for sd,n in((1,'L'),(-1,'R')):
        L+=[S.link('uz'+n,.05,(0,0,0),(.03,.03,.03)),S.link('rd'+n,.25,(LINK/2,0,0),(LINK,.028,.028))]
        J+=[S.joint('uz'+n,'bar','uz'+n,(0,sd*LY,0),'0 0 1'),S.joint('rd'+n,'uz'+n,'rd'+n,(0,0,0),'0 1 0')]
    open(f,'w').write(t.replace('</robot>','\n'.join(L+J)+'\n</robot>'));return f
S.urdf=urdf
class Car(S.Car):
    def __init__(s,*a,**k):
        super().__init__(*a,**k);P=np.array([v.PX,0,v.PZ])/1000;s.eye={}
        for sd,n in((1,'L'),(-1,'R')):
            com=np.array(p.getDynamicsInfo(s.id,s.J['rk'+n])[3]);e=np.array([0,sd*LY,(v.EYE-v.PZ)/1000])-com;s.eye[n]=e
            c=p.createConstraint(s.id,s.J['rd'+n],s.id,s.J['rk'+n],p.JOINT_POINT2POINT,[0,0,0],[LINK/2,0,0],list(e));p.changeConstraint(c,maxForce=2e4)
        s.ref=dict.fromkeys(s.steer,0.);s.rate=dict.fromkeys(s.steer,0.);s.load=dict.fromkeys(s.steer,0.);s.gap=0.;s.lag=0.;s.LG=[]
    def close(s):       # 球头合得拢吗：拉杆头和立臂孔差多少毫米
        for n in 'LR':
            a=p.getLinkState(s.id,s.J['rd'+n],computeForwardKinematics=1);b=p.getLinkState(s.id,s.J['rk'+n],computeForwardKinematics=1);g=lambda q,e:np.array(p.multiplyTransforms(q[0],q[1],list(e),[0,0,0,1])[0]);s.gap=max(s.gap,1000*np.linalg.norm(g(a,(LINK/2,0,0))-g(b,s.eye[n])))
    def step(s,vx,wz):
        st={k:p.getJointState(s.id,i) for k,i in s.J.items()};vel={}
        for k in s.w:
            sd=1 if k[2]=='L' else -1
            if k[0]=='m': vel[k]=(vx-wz*sd*v.YWM/1000)/S.R;continue
            X,y,j=(v.XF if k[0]=='f' else v.XR)/1000,sd*v.YS/1000,k[0]+'s'+k[2];fw=vx-wz*y
            if abs(vx)+abs(wz)>1e-3: s.steer[j]=max(-1.05,min(1.05,math.atan(X*wz/fw)))
            # 电机：最快 10 转/分，扛不动就停住；蜗杆自锁，外力推不回来
            q=st[j];s.load[j]+=(q[3]-s.load[j])*DT/.02;e=s.steer[j]-s.ref[j];d=max(-RATE,min(RATE,e/.08));o=s.load[j]*(1 if d>0 else -1);d*=max(0,min(1,(1-o/TMAX)*3));s.rate[j]=d;s.ref[j]+=d*DT;s.lag=max(s.lag,abs(q[0]-s.ref[j]))
            p.setJointMotorControl2(s.id,s.J[j],p.POSITION_CONTROL,s.ref[j],targetVelocity=d,force=300,positionGain=.12,velocityGain=1)
            a=q[0];vel[k]=((fw*math.cos(a)+X*wz*math.sin(a))-sd*wz*OFF-sd*(d+3*(s.ref[j]-a))*OFF)/S.R
        s.vel=vel
        for k in s.w:
            w=st[k][1];er=vel[k]-w;s.I[k]=max(-S.CAP,min(S.CAP,s.I[k]+(500*er-s.I[k]/LEAK)*DT));u=50*er+s.I[k];u=max(max(-S.CAP,-S.STALL*max(0,1+w/S.W0)),min(min(S.CAP,S.STALL*max(0,1-w/S.W0)),u));s.tau[k]=u
            p.setJointMotorControl2(s.id,s.J[k],p.TORQUE_CONTROL,force=u)
            if s.crr:
                ls=p.getLinkState(s.id,s.J[k],computeLinkVelocity=1);V=np.array(ls[6]);V[2]=0;n=np.linalg.norm(V)
                if n>1e-4: p.applyExternalForce(s.id,s.J[k],list(-V/n*s.crr*min(s.N[k],900)*math.tanh(n/.03)),ls[4],p.WORLD_FRAME)
        p.stepSimulation();s.N=dict.fromkeys(s.w,0.);inv={i:k for k,i in s.J.items()}
        for c in p.getContactPoints(s.id):
            k=inv.get(c[3])
            if k in s.N: s.N[k]+=c[9]
            else: s.hit[k or 'base']=s.hit.get(k or 'base',0)+1
    def rec(s):
        o,q,_=s.pose();b=np.array(p.multiplyTransforms(o,q,[-x for x in s.com],[0,0,0,1])[0]);g=lambda k:p.getJointState(s.id,s.J[k])[0]
        s.LG.append([*b,*q,*map(g,COL[7:]+['bar']),*[s.tau[k] for k in WH],*[s.N[k] for k in WH]])
WH=['fwL','fwR','mwL','mwR','rwL','rwR'];COL=['x','y','z','qx','qy','qz','qw','rkL','rkR','bgL','bgR','fsL','fsR','rsL','rsR']+WH
def run(a):
    name,mu,crr,T,plan,kw=a;S.world();hl=kw.get('hills');S.terrain(*hl) if hl else S.ground();L=kw.get('obs',[]);S.boxes(L)
    if hl:
        X,Y,Z=S.LASTZ;e=[abs(p.rayTest([X[i],Y[j],3],[X[i],Y[j],-3])[0][3][2]-Z[i,j]) for i in range(70,300,23) for j in range(8,90,9)];assert max(e)<.01,max(e)
    c=Car(mu,crr);R=lambda k:math.degrees(max(abs(np.array(c.LG)[:,k])))
    for i in range(int(T/DT)):
        t=i*DT
        if i%10==0: o,q,r=c.pose();vx,wz=(0,0) if t<.6 else plan(t,o[0],o[1],r[2])
        c.step(vx,wz)
        if i%round(1/DT/HZ)==0: c.rec();c.close()
        if abs(r[0])>1 or abs(r[1])>1: break
    A=np.array(c.LG);p.disconnect();yaw=np.unwrap([math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2)) for q in A[:,3:7]])
    info=dict(name=name,t=round(len(A)/HZ,1),走了=[round(float(q),2) for q in A[-1,:3]],转了=round(math.degrees(yaw[-1])),主摇臂=round(max(R(7),R(8)),1),前中梁=round(max(R(9),R(10)),1),转向=round(max(R(k) for k in range(11,15)),1),平衡杆=round(R(21),1),球头缝毫米=round(c.gap,2),腿被推歪度=round(math.degrees(c.lag),2),最大轮压=round(A[:,28:].max()),最大扭矩=round(abs(A[:,22:28]).max(),1),刮到=c.hit)
    d=dict(name=name,hz=HZ,n=len(A),w=A.shape[1],d=base64.b64encode(A.astype('<f4').tobytes()).decode(),box=[[round(q,4) for q in b] for b in L])
    if hl: X,Y,Z=S.LASTZ;d['hill']=dict(x0=float(X[0]),y0=float(Y[0]),d=.05,nx=len(X),ny=len(Y),z=base64.b64encode(np.round(Z*1e4).astype('<i2').tobytes()).decode())
    return info,d
def track(sp,path=lambda x:0.):       # 像人遥控一样，跟着一条线走
    def f(t,x,y,yaw):
        q=path(x+.5);e=q-y;want=max(-.6,min(.6,1.3*e))-yaw;k=max(-.9,min(.9,2.2*want));u=sp*min(1,(t-.6)/1);return u,u*k
    return f
def spin(t,x,y,yaw):              # 先走一小段，停下把腿打斜，原地转一圈，回正
    if t<2.6: return .45*min(1,(t-.6)/.5,(2.6-t)/.5),0
    if t<4.2: return 0,.002
    if t<13.2: return 0,.8*min(1,(t-4.2)/.6,(13.2-t)/.6)
    if t<15: return .0011,0
    return .45*min(1,(t-15)/.6),0
def slalom(t,x,y,yaw): u=.55*min(1,(t-.6)/1);w=2*math.pi/11;q=max(0,t-1.5);g=lambda q:.85*math.sin(w*q)*min(1,q/3);return u,((g(q+.05)-g(q-.05 if q>.05 else 0))/(.1 if q>.05 else .05+q)+.8*(g(q)-yaw))*(q>0)
LOG=[(x,y,h/2,l,w_,h) for x,y,l,w_,h in((1.6,.42,.55,.62,.12),(2.75,-.42,.55,.62,.12),(3.9,.42,.55,.62,.12),(5.05,-.42,.55,.62,.12),(6.5,0,1.,1.6,.12))]
def jobs(): return [('左右错开的坎',.7,.05,19,track(.5),dict(obs=LOG)),('碎石地',.6,.12,21,track(.45),dict(obs=S.field(int(os.environ.get('SEED','4')),.15,60))),
  ('沿围栏走沙地',.6,.15,21,track(.55,lambda x:.25*math.sin(x*.8)),dict(hills=(3,.35,2.6))),('绕弯',.7,.05,23,slalom,{}),('原地转圈',.55,.15,17.5,spin,{})]
def go(i): return run(jobs()[i])
if __name__=='__main__':
    t0=time.time()
    with ProcessPoolExecutor(5) as e: R=list(e.map(go,[int(q) for q in sys.argv[1:]] or range(5)))
    for i,_ in R: print(json.dumps(i,ensure_ascii=False))
    if len(sys.argv)==1: json.dump([d for _,d in R],open(os.path.join(H,'运行数据.json'),'w',encoding='utf8'),ensure_ascii=False)
    print('用时',round(time.time()-t0),'秒')
