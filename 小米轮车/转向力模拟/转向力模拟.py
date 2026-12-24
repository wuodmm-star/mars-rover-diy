"""小米轮车转向力模拟：整车刚体 + 六轮 + 摇臂 + 平衡杆；四个舵机力气有上限。单位 米 公斤 秒。
python zx.py 场景 舵机公斤厘米(0=无限大)"""
import pychrono as c,pychrono.vehicle as veh,pychrono.pardisomkl as mkl,numpy as np,math,json,sys,os
V=lambda *a:c.ChVector3d(*[float(x) for x in a]);QY=c.QuatFromAngleX(-math.pi/2);A3=lambda q:np.array([q.x,q.y,q.z])
R=.1275;W=.070;YWc=.285;YS=.285-float(os.environ.get('OFF','.0675'));TILT=math.radians(float(os.environ.get('TILT','0')));STOP=int(os.environ.get('STOP','0'));D=YWc-YS;XF,XR=.390,-.450;PV=(-.015,.4695);BG=(.0948,.3597)
SOFT=dict(Kphi=8e5,Kc=500.,n=1.1,co=500.,phi=29.,j=.02);DRY=dict(Kphi=1.53e6,Kc=990.,n=1.1,co=1040.,phi=30.,j=.015)
ramp=lambda t,t0,a,r=30:math.radians(max(-abs(a),min(abs(a),math.copysign(max(0,t-t0)*r,a))))
# st(t)=前轮角(后轮相反), v(t)=车速, mode: 锁=轮子刹住 跟=轮子配合着滚
go=lambda t,t0,v,r=.5:v*min(1,max(0,(t-t0)/r))
rk=lambda x,h,yy=.285:[(x,yy,h/2,.3,.3,h)]
# st(t)=所有前轮一起打的角（停着时用）；wz(t)=转弯角速度，按转弯圆心算每个轮子的角和转速；mode 锁=轮子刹死 跟=轮子配合着滚
SC={
 '硬地 停着拧 轮子刹死':dict(T=4,st=lambda t:ramp(t,1,45),mode='锁'),
 '硬地 停着拧 轮子跟着滚':dict(T=4,st=lambda t:ramp(t,1,45),mode='跟'),
 '硬地 边走边转弯':dict(T=6,v=lambda t:go(t,.5,.8),wz=lambda t:go(t,2,.8,1.)),
 '硬地 原地转圈':dict(T=8,v=lambda t:0,wz=lambda t:.002*(t>1)+go(t,4.5,.6)),
 '松沙 停着拧 轮子刹死':dict(T=4,soil=SOFT,st=lambda t:ramp(t,1,45),mode='锁'),
 '松沙 停着拧 轮子跟着滚':dict(T=4,soil=SOFT,st=lambda t:ramp(t,1,45),mode='跟'),
 '松沙 边走边转弯':dict(T=6,soil=SOFT,v=lambda t:go(t,.5,.6),wz=lambda t:go(t,2,.6,1.)),
 '松沙坡15度 边爬边转弯':dict(T=6,soil=SOFT,slope=15,v=lambda t:go(t,.3,.5),wz=lambda t:go(t,2.5,.4,1.)),
 '左前轮卡在5厘米沟里拧':dict(T=4,wide=1,st=lambda t:ramp(t,1,45),mode='跟',obs=[(.39,.285+k*.105,.025,.5,.12,.05) for k in(1,-1)]),
 '撞8厘米石头 3公里 正中':dict(T=4,wide=1,v=lambda t:go(t,.5,.83),obs=rk(1.55,.08,0.285)),
 '撞8厘米石头 1公里 正中':dict(T=6,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.08,0.285)),
 '顶住大石头 正中':dict(T=5,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.4,0.285)),
 '撞8厘米石头 3公里 外边沿':dict(T=4,wide=1,v=lambda t:go(t,.5,.83),obs=rk(1.55,.08,0.45)),
 '撞8厘米石头 1公里 外边沿':dict(T=6,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.08,0.45)),
 '顶住大石头 外边沿':dict(T=5,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.4,0.45)),
 '撞8厘米石头 3公里 里边沿':dict(T=4,wide=1,v=lambda t:go(t,.5,.83),obs=rk(1.55,.08,0.12)),
 '撞8厘米石头 1公里 里边沿':dict(T=6,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.08,0.12)),
 '顶住大石头 里边沿':dict(T=5,wide=1,v=lambda t:go(t,.5,.28),obs=rk(1.05,.4,0.12)),}
def run(name,kg):
    q=SC[name];soil=q.get('soil');dt=1e-3 if soil else 5e-4;cap=kg*.0980665 if kg else 1e4
    y=c.ChSystemSMC();y.SetCollisionSystemType(c.ChCollisionSystem.Type_BULLET);a=math.radians(q.get('slope',0));y.SetGravitationalAcceleration(V(-9.81*math.sin(a),0,-9.81*math.cos(a)));y.UseMaterialProperties(False);y.SetContactForceModel(c.ChSystemSMC.Hooke);y.SetTangentialDisplacementModel(c.ChSystemSMC.MultiStep)
    s=mkl.ChSolverPardisoMKL();s.LockSparsityPattern(False);y.SetSolver(s);y.SetTimestepperType(c.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED);y.SetNumThreads(1,1,1)
    m=c.ChContactMaterialSMC();m.SetFriction(.8);m.SetKn(3e4);m.SetGn(400.);m.SetKt(2e4);m.SetGt(150.);m.SetRestitution(0.);z0=.006 if soil else .001
    def body(M,p,d):
        b=c.ChBody();b.SetMass(M);b.SetPos(V(p[0],p[1],p[2]+z0));b.SetInertiaXX(V(*[M/12*(d[1]**2+d[2]**2),M/12*(d[0]**2+d[2]**2),M/12*(d[0]**2+d[1]**2)]));y.AddBody(b);return b
    def rev(b1,b2,p,rot): l=c.ChLinkMateGeneric(True,True,True,True,True,False);l.Initialize(b1,b2,c.ChFramed(V(p[0],p[1],p[2]+z0),rot));y.AddLink(l);return l
    car=body(19.5,(0,0,.43),(.5,.33,.26));bar=body(.65,(-.165,0,.62),(.03,.42,.03));rev(bar,car,(-.165,0,.60),c.QUNIT)
    S,WH,BO,ST=[],[],[],[]
    for sd,t in((1,'左'),(-1,'右')):
        rk=body(2.7,(-.16,sd*.2175,.45),(.6,.06,.15));rev(rk,car,(PV[0],sd*.18,PV[1]),QY)
        l=c.ChLinkDistance();l.Initialize(bar,rk,False,V(-.165,sd*.195,.643+z0),V(-.015,sd*.195,.643+z0));y.AddLink(l)
        bo=body(2.4,(.20,sd*.2175,.37),(.5,.06,.25));lk=rev(bo,rk,(BG[0],sd*.2175,BG[1]),QY);ST.append([rk,bo,rk.AddAccumulator(),bo.AddAccumulator()])
        for n,X,par in(('前',XF,bo),('中',0,bo),('后',XR,rk)):
            w=body(3.4,(X,sd*YWc,R),(.1,.1,.1));w.SetInertiaXX(V(.022,.035,.022))
            if soil: w.AddCollisionShape(c.ChCollisionShapeCylinder(m,R,W),c.ChFramed(V(0,0,0),QY))
            else: w.AddCollisionShape(c.ChCollisionShapeCylinder(m,R,W if q.get('wide') else .025),c.ChFramed(V(0,0,0),QY))     # 硬地：接触只有一小块，用 25 毫米宽等效真轮胎印的拧转摩擦
            w.EnableCollision(True);h=par
            if n!='中':
                h=body(.65,(X,sd*YS,.23),(.04,.05,.25));mo=c.ChLinkMotorRotationTorque();mo.Initialize(h,par,c.ChFramed(V(X,sd*(YS-.35*math.tan(TILT)),.35+z0),c.QuatFromAngleX(sd*TILT)));f=c.ChFunctionSetpoint();mo.SetTorqueFunction(f);y.AddLink(mo);S.append([n+t,mo,f,sd,1 if n=='前' else -1,X])
            mw=c.ChLinkMotorRotationTorque();mw.Initialize(w,h,c.ChFramed(V(X,sd*YWc,R+z0),QY));f=c.ChFunctionSetpoint();mw.SetTorqueFunction(f);y.AddLink(mw);WH.append([n+t,mw,f,sd,X,0.]);BO.append(w)
    if soil:
        te=veh.SCMTerrain(y);te.SetSoilParameters(soil['Kphi'],soil['Kc'],soil['n'],soil['co'],soil['phi'],soil['j'],2e8,3e4);te.SetReferenceFrame(c.ChCoordsysd(V(1.6,0,0),c.QUNIT));te.Initialize(6.,1.6,.02)
        for w in BO: te.AddActiveDomain(w,V(0,0,0),V(.36,.36,.36))
    else:
        for o in[(0,0,-.25,30,30,.5)]+list(q.get('obs',())): g=c.ChBodyEasyBox(o[3],o[4],o[5],1000,False,True,m);g.SetPos(V(*o[:3]));g.SetFixed(True);y.AddBody(g)
    kp=(cap/.05 if kg else 1200.);kp=min(kp,1200.);kd=2*.8*math.sqrt(kp*.06);w0=math.radians(60)/.17;rec=[];DG=[];sm=np.zeros(4);k1=dt/.02;tr=0.;N=int(q['T']/dt)
    for i in range(N):
        t=i*dt;v=q.get('v',lambda t:0)(t);wz=q.get('wz',lambda t:0)(t);ang={};row=[t]
        for k,Sk in enumerate(S):
            n,mo,f,sd,fr,X=Sk[:6]
            if len(Sk)<7: Sk.append(0.)
            old=Sk[6]
            if 'st' in q: aim=q['st'](t)*fr
            elif abs(wz)>1e-4: fw=v-wz*sd*YS;aim=math.atan(X*wz/fw) if abs(fw)>1e-6 else 0.
            else: aim=old
            want=old+max(-math.radians(40)*dt,min(math.radians(40)*dt,aim-old));Sk[6]=want
            an=mo.GetMotorAngle();om=mo.GetMotorAngleDt();u=kp*(want-an)-kd*om+kd*(want-old)/dt*(t>1.05)
            hi=cap*max(0,1-max(0,om)/w0) if kg else cap;lo=-cap*max(0,1-max(0,-om)/w0) if kg else -cap;u=max(lo,min(hi,u));f.SetSetpoint(u,t);ang[n]=(an,om);sm[k]+=(u-sm[k])*k1;row+=[sm[k],math.degrees(an-want)]
        wr=wz if abs(wz)>.01 else 0.;bad=0
        for r in WH:
            n,mw,f,sd,X,I=r;an,om=ang.get(n,(0,0));w=mw.GetMotorAngleDt()
            if q.get('mode')=='锁': r[5]=max(-9.5,min(9.5,I-3000*w*dt));u=max(-9.5,min(9.5,-8*w+r[5]));f.SetSetpoint(u,t);continue
            fw=v-wr*sd*(YS if X else YWc);tg=(fw*math.cos(an)+(X*wr*math.sin(an)-sd*D*(om+wr) if X else 0))/R
            if tg>.5 and w<.5*tg and t>1.1: bad=1
            if tr>.1: r[5]=0.;f.SetSetpoint(max(-2.,min(2.,-1.*w)),t);continue
            e=tg-w;r[5]=max(-9.5,min(9.5,I+40*e*dt));u=max(-9.5,min(9.5,3*e+r[5]));f.SetSetpoint(u,t)
        if STOP and tr<=.1: tr=tr+dt if bad else 0.
        for ra,bb,ia,ib in ST:
            qq=ra.GetRot().GetConjugate()*bb.GetRot();th=2*math.atan2(qq.e2,qq.e0);ax=ra.GetRot().GetAxisY();om=(bb.GetAngVelParent()-ra.GetAngVelParent()).Dot(ax);o=abs(th)-math.radians(30);ra.EmptyAccumulator(ia);bb.EmptyAccumulator(ib)
            if o>0: sg=1 if th>0 else -1;Tq=-sg*max(0.,3e3*o+20*om*sg);bb.AccumulateTorque(ib,ax*Tq,False);ra.AccumulateTorque(ia,ax*(-Tq),False)
        row+=[r[5] for r in WH];p=car.GetPos();qy=car.GetRot();row+=[math.degrees(math.atan2(2*(qy.e0*qy.e3+qy.e1*qy.e2),1-2*(qy.e2**2+qy.e3**2))),p.x,p.y,p.z]
        if soil: te.Synchronize(t);y.DoStepDynamics(dt);te.Advance(dt)
        else: y.DoStepDynamics(dt)
        if i%int(.005/dt)==0: rec.append(row)
        if not soil and q.get('mode')=='锁' and i%200==0 and t>1.2: cf=A3(BO[0].GetContactForce());DG.append([round(t,1)]+[round(float(x)) for x in cf]+[round(math.degrees(WH[0][1].GetMotorAngle()),1),round(sm[0]*10.2)])
    r=np.array(rec)
    if DG: print('查',name,kg,DG[::3],flush=True)
    if np.isnan(r).any(): print(name,kg,'算崩',r[np.isnan(r).any(1).argmax(),0],flush=True);return
    b=r[r[:,0]>1.1];T=np.abs(b[:,1:9:2])/.0980665;E=np.abs(b[:,2:9:2])
    ld=[]
    if not soil:
        for w in BO: ld.append(round(float(A3(w.GetContactForce())[2])/9.81,1))
    o=dict(场景=name,偏置=round(D*1000),停=STOP,歪=round(math.degrees(TILT),1),舵机=kg or '无限大',最大=[round(float(x)) for x in T.max(0)],常用=[round(float(x)) for x in np.percentile(T,90,axis=0)],最大偏=[round(float(x),1) for x in E.max(0)],最后偏=[round(float(x),1) for x in E[-20:].mean(0)],车头转=round(float(b[-1,-4])),走了=round(float(b[-1,-3]-b[0,-3]),2),末轮载=ld,沉=round(1000*float(np.mean([R-w.GetPos().z for w in BO]))) if soil else 0,重=round(y_mass(y),1))
    o.pop('末轮载') if soil else 0
    print(json.dumps(o,ensure_ascii=False),flush=True);np.save(f'{name}_{kg}_{round(D*1000)}_{STOP}_{round(math.degrees(TILT))}.npy',r)
def y_mass(y): return sum(b.GetMass() for b in y.GetBodies() if not b.IsFixed())
if __name__=='__main__': run(sys.argv[1],int(sys.argv[2]))
