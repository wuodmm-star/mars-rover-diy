"""火星车行驶模拟（pybullet，刚体 + 轮胎弹性）。尺寸从 整车.py 读；重量分布是估算。
沙地用"摩擦小 + 沙子往后推轮子的阻力"近似（阻力 = 系数 x 轮压，也占用抓地力），不算下陷。运行：d:/anconda/envs/pytorch/python.exe 行驶模拟.py"""
import pybullet as p,numpy as np,math,os,sys,time,json,importlib.util,tempfile
from concurrent.futures import ProcessPoolExecutor
H=os.path.dirname(os.path.abspath(__file__))
s=importlib.util.spec_from_file_location('v',os.path.join(H,'..','整车','整车.py'));v=importlib.util.module_from_spec(s);s.loader.exec_module(v)
G=9.81;DT=1/1000;R=v.WR/1000;W=.088
MOT=os.environ.get('MOT','200')        # 竖电机减速比 100 / 200；'old'=横的 36GP-555。数字来自卖家表：额定 kg·cm、额定转、空转、极限 kg·cm
_r,_n,_n0,_c={'100':(16,64,80,25),'200':(28,32,40,36),'old':(75,0,58,75)}[MOT]
CAP=_c*G/100;STALL=_r/(1-_n/_n0)*G/100;W0=_n0*2*math.pi/60;SERVO=25*G/100;BLIM=float(os.environ.get('BLIM','30.3'));RLIM=float(os.environ.get('RLIM','20.7'))
m=lambda *a:tuple(x/1000 for x in a)
def link(name,mass,com,size,cols=''):
    a,b,c=size;I=[mass*(b*b+c*c)/12,mass*(a*a+c*c)/12,mass*(a*a+b*b)/12];o=' '.join(map(str,com))
    return f'<link name="{name}"><inertial><origin xyz="{o}"/><mass value="{mass}"/><inertia ixx="{I[0]}" iyy="{I[1]}" izz="{I[2]}" ixy="0" ixz="0" iyz="0"/></inertial>{cols}</link>'
UP=int(os.environ.get('UP','1'));GUARD=0;STEEL=int(os.environ.get('STEEL','0'))   # 1=有护板 / 悬挂方管和折角板用钢
def cb(c,sz,ry=0): return f'<collision><origin xyz="{c[0]} {c[1]} {c[2]}" rpy="0 {ry} 0"/><geometry><box size="{sz[0]} {sz[1]} {sz[2]}"/></geometry></collision>'
def cy(c,r,l): return f'<collision><origin xyz="{c[0]} {c[1]} {c[2]}" rpy="{math.pi/2} 0 0"/><geometry><cylinder radius="{r}" length="{l}"/></geometry></collision>'
def joint(n,a,b,o,ax,lim=None):
    t='revolute' if lim else 'continuous';l=f'<limit lower="{-lim}" upper="{lim}" effort="1000" velocity="100"/>' if lim else ''
    return f'<joint name="{n}" type="{t}"><parent link="{a}"/><child link="{b}"/><origin xyz="{o[0]} {o[1]} {o[2]}"/><axis xyz="{ax}"/>{l}</joint>'
# 车身各块重量(公斤)和重心(毫米)：管子接头 / 面板 / 电池 / 电脑 / 电路板线材 / 相机 / 轴承座平衡杆等
BODY=[(1.25,-10,0,283),(.86,-10,0,283),(.55,94,0,227),(.75,75,0,318),(.8,-60,0,255),(.45,150,0,450),(.55,-60,0,370)]
def low(x,y,z,sd,mid):
    '''电机支架下半截和护板（y=轮子中心）。没有护板时中轮支架是斜着的'''
    if UP:                                         # 一整条竖壳，齿轮箱下端离轴 20 毫米；中轮顺着斜梁斜 45 度
        a=math.pi/4*mid;f=lambda d:(x+d*math.sin(a),y-sd*.0685,z+d*math.cos(a))
        return cb(f(.047),(.054,.044,.14),a)
    o=cb((x,y-sd*.067,z),(.048,.034,.048),math.pi/4 if mid and not GUARD else 0)
    if GUARD:
        a=math.radians(v.GA);g=v.GL_/1000;c=-sd*.098
        o+=cb((x,y+c,z-.02475),(.049,.096,.0015))+''.join(cb((x+q*(.024+g/2*math.cos(a)),y+c,z-.02475+g/2*math.sin(a)),(g,.096,.0015),-q*a) for q in(1,-1))
    return o
extra=0
def urdf(mass_extra=0.):
    g=.13*GUARD;B=BODY+([(.4,100,0,360)] if GUARD else [])+([(mass_extra,-10,0,370)] if mass_extra else []);M=sum(b[0] for b in B);c=[sum(b[0]*b[i] for b in B)/M/1000 for i in(1,2,3)]
    L=[link('base',M,c,(.33,.224,.2),cb(m(-10,0,282),m(336,230,160)))];J=[]
    for sd,t in((1,'L'),(-1,'R')):
        y=sd*v.YR/1000;yw=sd*v.YW/1000;ys=sd*v.YS/1000;P=m(v.PX,0,v.PZ);Bp=m(v.BX,0,v.BZ)
        rel=lambda x,yy,z,o:(x/1000-o[0],yy,z/1000-o[2])
        # 摇臂（含后转向固定座、舵机）
        L.append(link('rk'+t,.65+.4*STEEL,rel(-190,y,335,P),(.33,.03,.08),cb(rel(-190,y,313,P),(.3,.02,.02))));J.append(joint('rk'+t,'base','rk'+t,P,'0 1 0',math.radians(RLIM)))
        L.append(link('bg'+t,1.13+g+.36*STEEL,rel(110,y,250,Bp),(.3,.04,.2),cb(rel(66,y,203,Bp),(.05,.02,.05))+('' if UP else cy(rel(0,sd*.135,85,Bp),.021,.1))+low(*rel(0,yw,85,Bp),sd,1)));J.append(joint('bg'+t,'rk'+t,'bg'+t,(Bp[0]-P[0],0,Bp[2]-P[2]),'0 1 0',math.radians(BLIM)))
        for q,par,X,o in(('f','bg',v.XF,Bp),('r','rk',v.XR,P)):
            L.append(link(q+'s'+t,.62+g+.07*STEEL,(0,-sd*.02,.12),(.06,.12,.15),('' if UP else cy((0,sd*(.135)-ys,.085),.021,.1))+cb((0,0,.16),(.03,.03,.1))+low(0,yw-ys,.085,sd,-1 if q=='f' else 1)));J.append(joint(q+'s'+t,par+t,q+'s'+t,(X/1000-o[0],ys,-o[2]),'0 0 1',1.6))
            L.append(link(q+'w'+t,.55,(0,0,0),(.13,.088,.13),cy((0,0,0),R,W)));J.append(joint(q+'w'+t,q+'s'+t,q+'w'+t,(0,yw-ys,R),'0 1 0'))
        L.append(link('mw'+t,.55,(0,0,0),(.13,.088,.13),cy((0,0,0),R,W)));J.append(joint('mw'+t,'bg'+t,'mw'+t,(-Bp[0],yw,R-Bp[2]),'0 1 0'))
    f=os.path.join(tempfile.gettempdir(),f'osr_{os.getpid()}_{time.time_ns()}.urdf')
    with open(f,'w') as q: q.write('<robot name="osr">'+'\n'+'\n'.join(L+J).replace('><','>\n<')+'\n</robot>')
    return f
class Car:
    def __init__(s,mu,crr,z=.004,extra=0.,x=0):
        f=urdf(extra)
        for _ in range(20):
            try: s.id=p.loadURDF(f,[0,0,0]);break
            except p.error: time.sleep(.2)
        os.remove(f);c=p.getDynamicsInfo(s.id,-1)[3];p.resetBasePositionAndOrientation(s.id,[c[0]+x,c[1],c[2]+z],[0,0,0,1]);s.com=c
        s.J={p.getJointInfo(s.id,i)[1].decode():i for i in range(p.getNumJoints(s.id))};s.w=[k for k in s.J if k[1]=='w'];s.crr=crr;s.I={k:0 for k in s.w};s.N={k:0 for k in s.w}
        s.mass=sum(p.getDynamicsInfo(s.id,i)[0] for i in range(-1,len(s.J)));p.changeDynamics(s.id,-1,lateralFriction=.3,linearDamping=0,angularDamping=0)
        for k,i in s.J.items():
            p.setJointMotorControl2(s.id,i,p.VELOCITY_CONTROL,force=0);p.changeDynamics(s.id,i,lateralFriction=mu if k in s.w else .3,jointDamping=.02,linearDamping=0,angularDamping=0)
            if k in s.w: p.changeDynamics(s.id,i,contactStiffness=2.5e4,contactDamping=250,rollingFriction=0)
        s.steer=dict.fromkeys(['fsL','fsR','rsL','rsR'],0.);s.tau={k:0 for k in s.w};s.log=[];s.hit={};s.mh=0;s.mF=0.;s.W=0.;s.E=0.
    def step(s,vel):
        st={k:p.getJointState(s.id,i) for k,i in s.J.items()}
        e=st['rkL'][0]+st['rkR'][0];de=st['rkL'][1]+st['rkR'][1];T=-600*e-12*de                     # 平衡杆：左右反向联动
        for k in('rkL','rkR'): p.setJointMotorControl2(s.id,s.J[k],p.TORQUE_CONTROL,force=T)
        s.diff=T
        for k in s.w:
            w=st[k][1];t=vel[k] if isinstance(vel,dict) else vel;er=t-w;s.I[k]=max(-CAP,min(CAP,s.I[k]+30*er*DT));u=3*er+s.I[k]
            hi=min(CAP,STALL*max(0,1-w/W0));lo=max(-CAP,-STALL*max(0,1+w/W0));u=max(lo,min(hi,u));s.tau[k]=u;s.W+=abs(u*w)*DT
            p.setJointMotorControl2(s.id,s.J[k],p.TORQUE_CONTROL,force=u)
            if s.crr:
                ls=p.getLinkState(s.id,s.J[k],computeLinkVelocity=1);V=np.array(ls[6]);V[2]=0;n=np.linalg.norm(V)
                if n>1e-4: p.applyExternalForce(s.id,s.J[k],list(-V/n*s.crr*min(s.N[k],150)*math.tanh(n/.03)),ls[4],p.WORLD_FRAME)
        for k,a in s.steer.items(): p.setJointMotorControl2(s.id,s.J[k],p.POSITION_CONTROL,a,force=SERVO,maxVelocity=3,positionGain=.05)
        p.stepSimulation()
        N=dict.fromkeys(s.w,0.);s.F={k:np.zeros(3) for k in s.w}
        inv={i:k for k,i in s.J.items()}
        for c in p.getContactPoints(s.id):
            k=inv.get(c[3])
            if k is not None and k not in N or c[3]==-1: s.hit[k or 'base']=s.hit.get(k or 'base',0)+1
            if k and (k[:2]=='bg' or k[1]=='s') and c[9]>1:                 # 石头直接顶到电机（离电机轴线 22 毫米以内）
                s.mh+=1;s.mF=max(s.mF,c[9])
            if k in N: f=c[9]*np.array(c[7])+c[10]*np.array(c[11])+c[12]*np.array(c[13]);s.F[k]+=f;N[k]+=c[9]
        s.N=N
    def pose(s):
        o,q=p.getBasePositionAndOrientation(s.id);r=p.getEulerFromQuaternion(q);return o,q,r
    def rec(s):
        o,q,_=s.pose();b=np.array(o)-np.array(p.multiplyTransforms([0,0,0],q,s.com,[0,0,0,1])[0]);g=lambda k:p.getJointState(s.id,s.J[k])[0]
        s.log.append([round(float(x),4) for x in(*b,*q,g('rkL'),g('rkR'),g('bgL'),g('bgR'),g('fsL'),g('fsR'),g('rsL'),g('rsR'))])
def world(tilt=(0,0,0)):
    p.connect(p.DIRECT);p.setTimeStep(DT);p.setPhysicsEngineParameter(numSolverIterations=80);a,b=tilt[:2]
    p.setGravity(-G*math.sin(a)*1,G*math.sin(b),-G*math.cos(a)*math.cos(b))       # 用倾斜的重力代替斜坡
def ground(mu=1):
    c=p.createCollisionShape(p.GEOM_BOX,halfExtents=[30,30,.5]);g=p.createMultiBody(0,c,-1,[0,0,-.5]);p.changeDynamics(g,-1,lateralFriction=1)
def boxes(L):
    for x,y,z,a,b,c in L: g=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[a/2,b/2,c/2]),-1,[x,y,z]);p.changeDynamics(g,-1,lateralFriction=1)
def drive(name,mu,crr,tilt=(0,0),obs=(),hills=None,T=12,vel=5.,extra=0.,goal=None,rec=0,steer=None,settle=.8):
    vel=min(vel,W0*.93);world(tilt);(terrain(*hills) if hills else ground());boxes(obs);c=Car(mu,crr,extra=extra);A=[];tm=[];Fp=np.zeros(3);Nmax=0;D=0;st0=None
    for i in range(int(T/DT)):
        t=i*DT;
        if steer and t>.3: c.steer.update(steer[0])
        if not steer and i%10==0:                                  # 像人遥控一样修正方向：前轮打向、后轮反打
            o,q,rr=c.pose();a=max(-.5,min(.5,-1.2*rr[2]-1.0*o[1]));c.steer.update(fsL=a,fsR=a,rsL=-a,rsR=-a)
        c.step(0 if t<settle else (steer[1] if steer else vel*min(1,(t-settle)/.5)))
        if t>settle+.5:
            tm.append([abs(c.tau[k]) for k in c.w])
            for k in c.w: Fp=np.maximum(Fp,abs(c.F[k]));Nmax=max(Nmax,c.N[k])
            D=max(D,abs(c.diff))
        if t<settle: x0=c.pose()[0][0]
        if i%5==0: o,q,r=c.pose();A.append((t,*o,*r,*[p.getJointState(c.id,c.J[k])[0] for k in('rkL','bgL','bgR')]))
        if rec and i%int(1/DT/rec)==0: c.rec()
        o=c.pose()
        if abs(o[2][0])>1.3 or abs(o[2][1])>1.3: break
        if goal and o[0][0]>goal: break
    A=np.array(A);A[:,6]=np.unwrap(A[:,6]);tm=np.array(tm);e=dict(name=name,mass=round(c.mass,1),t=round(A[-1,0],1),dist=round(A[-1,1]-x0,2),speed=round((A[-1,1]-A[int(len(A)*.6),1])/(A[-1,0]-A[int(len(A)*.6),0]),2),ok=bool(goal is None or A[-1,1]>goal-.05),
      tau_mean=round(float(tm.mean()),2),tau_rms_max=round(float(np.sqrt((tm**2).mean(0)).max()),2),tau_peak=round(float(np.percentile(tm,99.5)),2),N_peak=round(Nmax),F_peak=[round(float(x)) for x in Fp],diffT=round(D,1),
      roll=round(math.degrees(abs(A[:,4]).max()),1),pitch=round(math.degrees(abs(A[:,5]).max()),1),rk=round(math.degrees(abs(A[:,7]).max()),1),bg=round(math.degrees(abs(A[:,8:]).max()),1),yaw=round(math.degrees(A[-1,6]),0),hit={k:n for k,n in c.hit.items() if n>200},motor_ms=c.mh,P=round(c.W/max(A[-1,0]-settle,.1),1),motor_F=round(c.mF))
    if rec: e['log']=c.log
    p.disconnect();return e
def tip(kind):
    '''慢慢加大坡度，直到某侧轮子全部离地'''
    world();ground();c=Car(2.,0);lim=None
    for i in range(int(26/DT)):
        t=i*DT;a=math.radians(max(0,t-1)*2.2);g=dict(side=(0,G*math.sin(a)),up=(-G*math.sin(a),0),down=(G*math.sin(a),0))[kind];p.setGravity(*g,-G*math.cos(a));c.step(0)
        for k in c.w: p.setJointMotorControl2(c.id,c.J[k],p.VELOCITY_CONTROL,targetVelocity=0,force=50)
        _,_,r=c.pose()
        if abs(r[0])>.35 or abs(r[1])>.5: lim=math.degrees(a);break
    p.disconnect();return dict(name='侧翻极限 '+kind,deg=round(lim or 99,1))
def field(seed,h,n=70):
    r=np.random.default_rng(seed);L=[]
    for _ in range(n):
        a,b=r.uniform(.12,.4,2);c=r.uniform(.02,h);L.append((r.uniform(.6,6.5),r.uniform(-.45,.45),c/2-.0,a,b,c))
    return L
def terrain(seed,amp,wl):
    '''起伏沙地：随机波叠加，最高和最低差约 amp 米，波长约 wl 米；起点附近是平的'''
    r=np.random.default_rng(seed);n=(320,96);d=.05;x=(np.arange(n[0])-60)*d;y=(np.arange(n[1])-n[1]/2)*d;X,Y=np.meshgrid(x,y,indexing='ij');Z=0*X
    for _ in range(24): a=r.uniform(0,2*math.pi);k=2*math.pi/(wl*r.uniform(.7,2));Z+=np.sin(k*(X*math.cos(a)+Y*math.sin(a))+r.uniform(0,6.3))
    q=X<8;Z=Z/(np.percentile(Z[q],99)-np.percentile(Z[q],1))*amp;Z=(Z-Z.min())*np.clip((X-.5)/.8,0,1)
    global LASTZ;LASTZ=(x,y,Z)
    c=p.createCollisionShape(p.GEOM_HEIGHTFIELD,meshScale=[d,d,1],heightfieldData=Z.T.flatten().tolist(),numHeightfieldRows=n[0],numHeightfieldColumns=n[1])
    g=p.createMultiBody(0,c);p.resetBasePositionAndOrientation(g,[(x[0]+x[-1])/2,0,(Z.max()+Z.min())/2],[0,0,0,1]);p.changeDynamics(g,-1,lateralFriction=1)
def servo(name,mu,crr,roll,N=1.):
    '''车停着，四个轮子一起从 0 打到 45 度再打回来。roll=轮子跟着慢慢滚'''
    world();ground();c=Car(mu,crr);q={k:[] for k in c.steer};err=[];T=0
    for i in range(int(5/DT)):
        t=i*DT;a=math.radians(45)*(min(1,max(0,(t-1)/1.2))-min(1,max(0,(t-3)/1.2)));da=math.radians(45)/1.2*((1<t<2.2)-(3<t<4.2))
        for k in c.steer: c.steer[k]=a*(1 if k[2]=='L' else -1)*(1 if k[0]=='f' else -1)
        vel={k:0. for k in c.w}
        if roll:
            for k in c.steer: vel[k[0]+'w'+k[2]]=-da*(1 if k[0]=='f' else -1)*.065/R
        c.step(vel)
        for k in c.steer:
            st=p.getJointState(c.id,c.J[k]);q[k].append(abs(st[3]));err.append(abs(st[0]-c.steer[k])) if t>1 else 0
    m_=max(np.sqrt(np.mean(np.square(x[1000:]))) for x in q.values());pk=max(np.percentile(x[1000:],99) for x in q.values());p.disconnect()
    return dict(name=name,servo_rms=round(float(m_),2),servo_peak=round(float(pk),2),servo_max=round(SERVO,2),err=round(math.degrees(max(err)),1),mass=round(c.mass,1))
STEP=lambda h,x=.6,L=5,y=0,w=3:[(x+L/2,y,h/2,L,w,h)]
def jobs():
    d=math.radians;J=[]
    J+=[(drive,('硬平地',.8,.03),{}),(drive,('松沙平地',.55,.2),{}),(drive,('很松的沙',.5,.3),{})]
    J+=[(drive,(f'沙坡{a}度',.55,.2,(d(a),0)),dict(T=10)) for a in(5,10,12,15,17,20)]+[(drive,(f'硬土坡{a}度',.8,.05,(d(a),0)),dict(T=10)) for a in(20,25,30)]
    J+=[(drive,(f'横着走沙坡{a}度',.55,.2,(0,d(a))),dict(T=8)) for a in(10,20)]
    J+=[(drive,(f'两侧台阶{int(h*100)}厘米 摩擦{mu}',mu,.05),dict(obs=STEP(h),T=16,vel=3.,goal=1.6)) for h in(.05,.08,.1,.12,.15,.18,.2) for mu in(.6,.8)]
    J+=[(drive,(f'单侧台阶{int(h*100)}厘米',.7,.05),dict(obs=STEP(h,y=1.5),T=14,vel=3.,goal=1.6)) for h in(.1,.15,.2)]
    J+=[(drive,(f'坑洼地{int(h*100)}厘米 第{q}片',.6,.12),dict(obs=field(q,h),T=30,vel=4.,goal=7.)) for h in(.06,.1,.14) for q in(1,2,3)]
    J+=[(drive,(f'起伏沙地 高差{int(h*100)}厘米 第{q}片',.6,.15),dict(hills=(q,h,.8),T=30,vel=4.,goal=7.)) for h in(.15,.2,.25,.3,.35) for q in(1,2,3)]
    al=math.atan2(v.XF/1000,.171);be=math.atan2(-v.XR/1000,.171);w=3.
    J+=[(drive,('原地转圈 硬地',.8,.03),dict(T=10,steer=(dict(fsL=-al,fsR=al,rsL=be,rsR=-be),dict(fwL=-w,mwL=-w*.6,rwL=-w,fwR=w,mwR=w*.6,rwR=w)))),(drive,('原地转圈 松沙',.55,.2),dict(T=10,steer=(dict(fsL=-al,fsR=al,rsL=be,rsR=-be),dict(fwL=-w,mwL=-w*.6,rwL=-w,fwR=w,mwR=w*.6,rwR=w))))]
    J+=[(servo,(f'舵机 {g} 轮子{w}',mu,c_,q),{}) for g,mu,c_ in(('硬地',.8,.03),('松沙',.55,.25)) for w,q in(('锁住',0),('跟着滚',1))]
    J+=[(tip,(k,),{}) for k in('side','up','down')]
    return J
def run(j):
    f,a,k=j
    try: return f(*a,**k)
    except Exception as e: return dict(name=str(a[0]),err=repr(e))
if __name__=='__main__':
    J=jobs()
    if sys.argv[1:]==['碎石对比']: J=[(drive,(f'碎石{round(h*100)}厘米 第{q}片',.6,.12),dict(obs=field(q,h),T=30,vel=4.,goal=7.)) for h in(.08,.1,.12,.14) for q in range(1,9)]
    elif len(sys.argv)>1: J=[j for j in J if any(q in str(j[1][0]) for q in sys.argv[1:])]
    out=[]
    with ProcessPoolExecutor(int(os.environ.get('NP','8'))) as e:
        for r in e.map(run,J): print(json.dumps(r,ensure_ascii=False),flush=True);out.append(r)
    if os.environ.get('OUT'): json.dump(out,open(os.environ['OUT'],'w',encoding='utf8'),ensure_ascii=False)
    if len(sys.argv)==1: json.dump(out,open(os.path.join(H,'结果.json'),'w',encoding='utf8'),ensure_ascii=False,indent=0)
