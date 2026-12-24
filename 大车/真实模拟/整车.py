"""大车真实模拟（Project Chrono）：后梁、斜梁、腿、转向轴、轮轴、主轴、平衡杆都是会弯会拧的梁；轴承、拉杆按图连；地面是硬地+石头，或会陷的沙。
在 Ubuntu 电脑上跑：~/anaconda3/envs/chrono_full/bin/python 整车.py 场景名"""
import pychrono as c,pychrono.fea as fea,pychrono.vehicle as veh,pychrono.pardisomkl as mkl
import numpy as np,math,json,os,sys,time
H=os.path.dirname(os.path.abspath(__file__));D=json.load(open(os.path.join(H,'车数据.json'),encoding='utf8'));K={k:(v/1000 if isinstance(v,(int,float)) else v) for k,v in D['K'].items()}
AXLE=float(os.environ.get('AXLE',str(K['AX'])));BSTOP=float(os.environ.get('BSTOP','27'));RSTOP=float(os.environ.get('RSTOP','40'));ROD=int(os.environ.get('ROD','1'));SOL=os.environ.get('SOL','mkl');BETA=float(os.environ.get('BETA','1.5e-4'));WALL=os.environ.get('WALL','2.2');V=lambda *a:c.ChVector3d(*[float(x) for x in a]);A3=lambda q:np.array([q.x,q.y,q.z]);r2=math.sqrt(.5)
QY=c.QuatFromAngleX(-math.pi/2)          # z 轴转到 +Y
E_AL,G_AL,E_ST,G_ST=69e9,26e9,206e9,79e9
def section(E,G,A,Iy,Iz,J,rho,damp=BETA):
    s=fea.ChBeamSectionEulerAdvancedGeneric();s.SetAxialRigidity(E*A);s.SetBendingRigidityY(E*Iy);s.SetBendingRigidityZ(E*Iz);s.SetTorsionRigidityX(G*J);s.SetMassPerUnitLength(rho*A);s.SetInertiaJxxPerUnitLength(rho*(Iy+Iz));s.SetRayleighDamping(damp);return s
def rnd(d,di=0): I=math.pi*(d**4-di**4)/64;return dict(A=math.pi*(d*d-di*di)/4,Iy=I,Iz=I,J=2*I,Wy=I/(d/2),Wz=I/(d/2),Wt=2*I/(d/2),E=E_ST,G=G_ST,rho=7850)
q=D['sec'][WALL];WT=q['Wt']
S={'4590':dict(A=q['A']*1e-6,Iy=q['Iv']*1e-12,Iz=q['Ih']*1e-12,J=q['J']*1e-12,Wy=q['Wv']*1e-9,Wz=q['Wh']*1e-9,Wt=WT*1e-9,E=E_AL,G=G_AL,rho=2700),
   '3030':dict(A=370e-6,Iy=3.3e-8,Iz=3.3e-8,J=4e-9,Wy=2.2e-6,Wz=2.2e-6,Wt=6e-7,E=E_AL,G=G_AL,rho=2700),
   's30':rnd(.030),'s25':rnd(.025),'s40':rnd(.040,.024),'axle':rnd(AXLE)}
t_,T_=K['TT'],K['TW'];I_=(T_**4-(T_-2*t_)**4)/12;m_=T_-t_
S['leg']=dict(A=T_**2-(T_-2*t_)**2,Iy=I_,Iz=I_,J=m_**3*t_,Wy=I_/(T_/2),Wz=I_/(T_/2),Wt=2*m_*m_*t_,E=E_ST,G=G_ST,rho=7850)
a,b_=S['leg'],S['s30'];S['legs30']={k:(a[k] if k in('E','G','rho') else a[k]+b_[k]) for k in a}
LIM={'4590':(170,98),'3030':(170,98),'s30':(550,317),'s25':(350,200),'s40':(350,200),'axle':(300,173),'leg':(355,205),'legs30':(355,205)}      # 屈服 正应力/剪应力 MPa
class Car:
    CAP=60.;W0=100*2*math.pi/60;LEAK=.25;RATE=10*2*math.pi/60
    def __init__(s,sys_,mat,z0=0.,extra=0.):
        s.sys=sys_;s.mesh=fea.ChMesh();s.mesh.SetAutomaticGravity(True);sys_.Add(s.mesh);s.B={};s.el=[];s.links={};s.z0=z0;s.secs={k:section(v['E'],v['G'],v['A'],v['Iy'],v['Iz'],v['J'],v['rho']) for k,v in S.items()};s.nodes={}
        L=D['lumps'];s.body('car',[L['body'],L['bodyL'],L['bodyR'],L['wire']]+([dict(m=extra,c=[-.015,0,.64],I=np.eye(3)*extra*.03)] if extra else []))
        car=s.B['car'];s.tyre=[]
        # 大钢轴
        yb=K['G']+.008+.025;ys=[-.392,-K['YR']-yb,-K['YR']+yb,-.18,0,.18,K['YR']-yb,K['YR']+yb,.392];N=s.chain('主轴','s40',[(K['PX'],y,K['PZ']) for y in ys],(0,0,1),2)
        for i,n in((3,'SK40右'),(5,'SK40左')): s.fix(n,N[i],car,A3(N[i].GetPos()))
        # 平衡杆
        n25=s.chain('平衡杆轴','s25',[(K['DX'],0,z) for z in(.7525,.8125,.871)],(1,0,0),2);s.mate('平衡杆下轴承',n25[0],car,(1,1,1,0,0,0));s.mate('平衡杆上轴承',n25[1],car,(1,1,0,0,0,0))
        nb=s.chain('平衡杆','3030',[(K['DX'],y,K['EYE']) for y in(-K['LY'],0,K['LY'])],(0,0,1),3);s.fix('平衡杆法兰',nb[1],n25[2],A3(nb[1].GetPos()))
        for sd,t in((1,'L'),(-1,'R')):
            f=lambda y:sd*y;YR=f(K['YR'])
            arm=s.body('arm'+t,[L['arm'+t]]);nA,nB=(N[7],N[6]) if sd>0 else (N[1],N[2])
            s.mate('主轴外轴承'+t,arm,nA,(1,1,0,0,0,0),QY);s.mate('主轴内轴承'+t,arm,nB,(1,1,1,0,0,0),QY)
            e=nb[2 if sd>0 else 0];p1,p2=np.array([K['DX'],f(K['LY']),K['EYE']]),np.array([K['PX'],f(K['LY']),K['EYE']])
            rd=s.body('rod'+t,[dict(m=.32,c=((p1+p2)/2).tolist(),I=np.diag([3e-5,1.1e-3,1.1e-3]).tolist())]) if ROD else None
            if ROD: s.mate('拉杆后球头'+t,rd,e,(1,1,1,1,0,0),None,p1+[0,0,z0]);s.mate('拉杆'+t,rd,arm,(1,1,1,0,0,0),None,p2+[0,0,z0])
            else: d=c.ChLinkDistance();d.Initialize(e,arm,False,e.GetPos(),V(K['PX'],f(K['LY']),K['EYE']+z0));sys_.AddLink(d);s.links['拉杆'+t]=d
            # 后梁
            rb=s.chain('后梁'+t,'4590',[(-.158,YR,K['PZ']),(-.544,YR,K['PZ'])],(0,1,0),4);s.fix('后梁根'+t,rb[0],arm,A3(rb[0].GetPos()))
            # 斜梁：上面是前轮，下面是中轮
            Bp=np.array([K['BX'],YR,K['BZ']]);u=np.array([r2,0,r2]);n=np.array([-r2,0,r2]);bp=lambda q_:Bp+q_*u-K['JO']*n
            bm=s.chain('斜梁'+t,'4590',[bp(-.254),bp(0),bp(.377)],(0,1,0),4);sad=s.body('sad'+t,[L['sad'+t]]);s.fix('关节座'+t,bm[1],sad,A3(bm[1].GetPos()));s.mate('关节轴承'+t,sad,arm,(1,1,1,1,1,0),QY,Bp+[0,0,z0])
            mxp=s.body('mxp'+t,[L['mxp'+t]]);s.fix('中轮夹板'+t,bm[0],mxp,A3(bm[0].GetPos()))
            for w,X,bn in(('f',K['XF'],bm[2]),('r',K['XR'],rb[1])):
                hd=s.body('head_'+w+t,[L['head_'+w+t]]);s.fix(('斜梁' if w=='f' else '后梁')+'头'+t,bn,hd,A3(bn.GetPos()));P=(X,f(K['YS']));z=lambda q_:K['PZ']+q_
                sh=s.chain('转向轴'+w+t,'s30',[(*P,z(0)),(*P,z(K['ZU'])),(*P,z(K['ZL'])),(*P,z(K['LT']))],(1,0,0),1)
                ov=s.chain('腿上段'+w+t,'legs30',[sh[-1],(*P,z(K['SB']))],(1,0,0),2);lg=s.chain('腿'+w+t,'leg',[ov[-1],(*P,K['R'])],(1,0,0),2)
                s.mate('转向上轴承'+w+t,sh[1],hd,(1,1,0,0,0,0));s.mate('转向下轴承'+w+t,sh[2],hd,(1,1,1,0,0,0))
                m=c.ChLinkMotorRotationAngle();m.SetSpindleConstraint(c.ChLinkMotorRotation.SpindleConstraint_FREE);m.Initialize(sh[0],hd,c.ChFramed(sh[0].GetPos()));g=c.ChFunctionSetpoint();m.SetAngleFunction(g);sys_.AddLink(m);s.steer=getattr(s,'steer',{});s.steer[w+t]=[m,g,0.]
                s.wheel(w+t,lg[-1],(X,f(K['YS']),K['R']),f(K['YW']),sd,mat)
            s.wheel('m'+t,mxp,(0,f(K['YR']+.0305),K['R']),f(K['YWM']),sd,mat)
        s.WH=list(s.wh);s.stops=[]
        for t in 'LR':
            for n,a,b,lim in(('斜梁顶死'+t,s.B['arm'+t],s.B['sad'+t],BSTOP),('主摇臂顶死'+t,car,s.B['arm'+t],RSTOP)): s.stops.append([n,a,b,a.AddAccumulator(),b.AddAccumulator(),math.radians(lim),0.,0.])
    def stop(s,dt):      # 关节转到头，铁碰铁顶住
        for q in s.stops:
            n,a,b,ia,ib,lim,old,_=q;r=a.GetRot().GetConjugate()*b.GetRot();th=2*math.atan2(r.e2,r.e0);om=(th-old)/dt;q[6]=th;o=abs(th)-lim;T=0.
            if o>0: sg=1 if th>0 else -1;T=-sg*max(0.,2e4*o+150*om*sg)
            q[7]=T;a.EmptyAccumulator(ia);b.EmptyAccumulator(ib)
            if T: ax=a.GetRot().GetAxisY();b.AccumulateTorque(ib,ax*T,False);a.AccumulateTorque(ia,ax*(-T),False)
    def body(s,n,Ls):
        M=sum(q['m'] for q in Ls);C=sum(q['m']*np.array(q['c']) for q in Ls)/M;J=sum(np.array(q['I'])+q['m']*((np.array(q['c'])-C)@(np.array(q['c'])-C)*np.eye(3)-np.outer(np.array(q['c'])-C,np.array(q['c'])-C)) for q in Ls)
        b=c.ChBody();b.SetMass(M);b.SetPos(V(*(C+[0,0,s.z0])));b.SetInertiaXX(V(*np.diag(J)));b.SetInertiaXY(V(J[0,1],J[0,2],J[1,2]));s.sys.AddBody(b);s.B[n]=b;b.com0=C;return b
    def node(s,p): n=fea.ChNodeFEAxyzrot(c.ChFramed(V(p[0],p[1],p[2]+s.z0)));s.mesh.AddNode(n);return n
    def chain(s,name,sec,P,ydir,ne):
        out=[p if hasattr(p,'GetPos') else s.node(p) for p in P]
        for a,b in zip(out,out[1:]):
            bd=fea.ChBuilderBeamEuler();bd.BuildBeam(s.mesh,s.secs[sec],ne,a,b,V(*ydir));s.el+=[(name,sec,e) for e in bd.GetLastBeamElements()]
        s.nodes.setdefault(name,[]).extend(out);return out
    def mate(s,name,a,b,m,Q=None,p=None):
        l=c.ChLinkMateGeneric(*[bool(x) for x in m]);l.Initialize(a,b,c.ChFramed(V(*p) if p is not None else (b if isinstance(b,fea.ChNodeFEAxyzrot) else a).GetPos(),Q or c.QUNIT));s.sys.AddLink(l);s.links[name]=l;return l
    def fix(s,name,a,b,p): return s.mate(name,a,b,(1,)*6,None,p)
    def wheel(s,n,nd,p,yw,sd,mat):
        s.wh=getattr(s,'wh',{});face=abs(yw)-K['W']/2-K['PROUD'];L=D['lumps'];hub=s.body('hub_'+n,[L['hub_'+n]]);e=nd if n[0]=='m' else s.chain('轮轴'+n,'axle',[nd,(p[0],sd*face,p[2])],(0,0,1),1)[1];s.fix('轮轴根'+n,e,hub,[p[0],sd*face,p[2]+s.z0])
        w=s.body('wheel_'+n,[L['wheel_'+n]]);w.SetInertiaXX(V(.065,.115,.065));w.SetInertiaXY(V(0,0,0));off=yw-w.com0[1]
        w.AddCollisionShape(c.ChCollisionShapeCylinder(mat,K['R'],K['W']),c.ChFramed(V(0,off,0),QY));w.EnableCollision(True);s.tyre.append(w)
        m=c.ChLinkMotorRotationTorque();m.Initialize(w,hub,c.ChFramed(V(p[0],yw,p[2]+s.z0),QY));g=c.ChFunctionSetpoint();m.SetTorqueFunction(g);s.sys.AddLink(m);s.wh[n]=[m,g,0.,0.];s.links['轮子轴承'+n]=m
    def control(s,t,dt,vx,wz):
        for n,q in s.steer.items():
            X=K['XF'] if n[0]=='f' else K['XR'];y=(1 if n[1]=='L' else -1)*K['YS'];fw=vx-wz*y;want=s.want.get(n,0.) if hasattr(s,'want') and s.want else (max(-1.05,min(1.05,math.atan(X*wz/fw))) if abs(vx)+abs(wz)>1e-3 else q[2])
            q[2]+=max(-s.RATE*dt,min(s.RATE*dt,want-q[2]));q[1].SetSetpoint(q[2],t)
        off=K['YW']-K['YS']
        for n,q in s.wh.items():
            sd=1 if n[1]=='L' else -1
            if n[0]=='m': v=vx-wz*sd*K['YWM']
            else: X=K['XF'] if n[0]=='f' else K['XR'];a=s.steer[n][2];fw=vx-wz*sd*K['YS'];v=fw*math.cos(a)+X*wz*math.sin(a)-sd*wz*off
            w=q[0].GetMotorAngleDt();er=v/K['R']-w;q[2]=max(-s.CAP,min(s.CAP,q[2]+(500*er-q[2]/s.LEAK)*dt));u=50*er+q[2];st=2*s.CAP;u=max(max(-s.CAP,-st*max(0,1+w/s.W0)),min(min(s.CAP,st*max(0,1-w/s.W0)),u));q[3]=u;q[1].SetSetpoint(u,t)
    def stress(s):      # 每段梁：名字 -> (合成应力/屈服, 弯曲 MPa, 扭剪 MPa)
        R={}
        for n,sec,e in s.el:
            q=S[sec];l=LIM[sec]
            for eta in(-1,1):
                F,M=c.ChVector3d(),c.ChVector3d();e.EvaluateSectionForceTorque(eta,F,M);sg=(abs(F.x)/q['A']+abs(M.y)/q['Wy']+abs(M.z)/q['Wz'])/1e6;ta=abs(M.x)/q['Wt']/1e6;u=math.hypot(sg/l[0],ta/l[1])
                if u>R.get(n,(0,))[0]: R[n]=(u,sg,ta)
        return R
    def pose(s): b=s.B['car'];q=b.GetRot();R=np.array([[q.GetAxisX().x,q.GetAxisY().x,q.GetAxisZ().x],[q.GetAxisX().y,q.GetAxisY().y,q.GetAxisZ().y],[q.GetAxisX().z,q.GetAxisY().z,q.GetAxisZ().z]]);return A3(b.GetPos())-R@b.com0,R
def react(l):
    try: w=l.GetReaction2();return A3(w.force),A3(w.torque)
    except Exception: return np.zeros(3),np.zeros(3)
def system(kn=float(os.environ.get('KN','4e4')),mu=.7):
    y=c.ChSystemSMC();y.SetCollisionSystemType(c.ChCollisionSystem.Type_BULLET);y.SetGravitationalAcceleration(V(0,0,-9.81));y.UseMaterialProperties(False);y.SetContactForceModel(c.ChSystemSMC.Hooke)
    v=mkl.ChSolverPardisoMKL() if SOL=='mkl' else c.ChSolverSparseQR() if SOL=='qr' else c.ChSolverSparseLU();v.LockSparsityPattern(False);v.UseSparsityPatternLearner(SOL!='mkl');y.SetSolver(v);y.SetTimestepperType(c.ChTimestepper.Type_EULER_IMPLICIT_LINEARIZED);y.SetNumThreads(1,1,1)
    m=c.ChContactMaterialSMC();m.SetFriction(mu);m.SetKn(kn);m.SetGn(900.);m.SetKt(kn*.6);m.SetGt(250.);m.SetRestitution(0.);return y,m
def box(y,m,x,yy,z,a,b,h,rot=0.):
    g=c.ChBodyEasyBox(a,b,h,1000,False,True,m);g.SetPos(V(x,yy,z));g.SetRot(c.QuatFromAngleZ(rot));g.SetFixed(True);y.AddBody(g);return g
