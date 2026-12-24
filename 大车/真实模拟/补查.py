"""模拟里原来没算的：车身框架会变形、断电溜车、转向电机和联轴器扛的扭矩。python 补查.py 框架|停车|转向 参数"""
import 整车 as Z
from 整车 import *
from 跑 import field,track,LOG,SOFT
YB=.18;ZL_,ZH=.485,.755;XS=[-.31,-.090,.054,.275];CR=[(-.31,0),(.275,0),(-.31,1),(.275,1),(-.018,0),(.115,0),(.185,0),(-.2645,1),(-.1655,1)]
class FCar(Car):
    """车身换成 21 根 3030 拼的架子（接头按焊死算，好读出接头要扛多大弯矩）；面板不帮忙"""
    def fix(s,name,a,b,p):
        if name[:4]!='SK40' : return super().fix(name,a,b,p)
        s.frame(); sd=1 if '左' in name else -1
        for j,x in enumerate((-.063,.027)): super().fix(f'SK40螺丝{name[-1]}{j}',s.fr[(sd,1,x)],a,A3(s.fr[(sd,1,x)].GetPos()))
    def mate(s,name,a,b,m,Q=None,p=None):
        if name[:3]=='平衡杆' and '轴承' in name: return super().mate(name,a,s.top if hasattr(s,'top') else s.tmp(),m,Q,p)
        return super().mate(name,a,b,m,Q,p)
    def tmp(s):
        s.top=s.body('bearing',[dict(m=1.9,c=[K['DX'],0,ZH],I=[[2e-3,0,0],[0,2e-3,0],[0,0,3e-3]])])
        for j in(7,8): Car.mate(s,f'轴承座{j}',s.cr[j][1],s.top,(1,1,1,1,1,1),None,A3(s.cr[j][1].GetPos()))
        return s.top
    def frame(s):
        if hasattr(s,'fr'): return
        s.fr={};s.cr=[];s.ends=[]
        for sd in(1,-1):
            for h,z in((0,ZL_),(1,ZH)):
                xs=sorted({*XS,*[x for x,q in CR if q==h],*((-.063,.027) if h else ())});N=s.chain('车架前后梁%s%s'%('上' if h else '下','L' if sd>0 else 'R'),'3030',[(x,sd*YB,z) for x in xs],(0,1,0),1)
                for x,n in zip(xs,N): s.fr[(sd,h,x)]=n
            for x in XS: k=len(s.el);s.chain('车架立柱','3030',[s.fr[(sd,0,x)],s.fr[(sd,1,x)]],(1,0,0),3);s.ends+=[(f'立柱{x:.2f}{"L" if sd>0 else "R"}',s.el[k][2],-1),(f'立柱{x:.2f}{"L" if sd>0 else "R"}',s.el[-1][2],1)]
        for x,h in CR:
            k=len(s.el);z=(ZL_,ZH)[h];m=s.node((x,0,z));s.chain('车架横梁','3030',[s.fr[(1,h,x)],m,s.fr[(-1,h,x)]],(1,0,0),2);s.cr.append([None,m]);s.ends+=[(f'横梁{x:.2f}{"上" if h else "下"}',s.el[k][2],-1),(f'横梁{x:.2f}{"上" if h else "下"}',s.el[-1][2],1)]
        car=s.B['car'];Car.mate(s,'装载1',s.cr[4][1],car,(1,1,1,0,0,1));Car.mate(s,'装载2',s.fr[(1,0,.115)],car,(0,0,1,0,0,0));Car.mate(s,'装载3',s.fr[(-1,0,.115)],car,(0,0,1,0,0,0))
    def joints(s):
        R={}
        for n,e,eta in s.ends:
            F,M=c.ChVector3d(),c.ChVector3d();e.EvaluateSectionForceTorque(eta,F,M);b=math.hypot(M.y,M.z);v=R.get(n,(0,0,0));R[n]=(max(v[0],b),max(v[1],abs(M.x)),max(v[2],F.x))
        return R
class SCar(Car):
    """转向电机不是死的：涡轮蜗杆只出 SLIP 牛米，超过就在联轴器上打滑；腿没到位时轮子帮着转"""
    SLIP=float(os.environ.get('SLIP','15'));HELP=int(os.environ.get('HELP','1'))
    def __init__(s,*a,**k):
        super().__init__(*a,**k);s.err={}
        for n,q in s.steer.items():
            q[0].SetMotorFunction(c.ChFunctionConst(0.)) if 0 else s.sys.RemoveLink(q[0]);sh,hd=s.nodes['转向轴'+n][0],s.B['head_'+n];m=c.ChLinkMotorRotationTorque();m.SetSpindleConstraint(c.ChLinkMotorRotation.SpindleConstraint_FREE);m.Initialize(sh,hd,c.ChFramed(sh.GetPos()));g=c.ChFunctionSetpoint();m.SetTorqueFunction(g);s.sys.AddLink(m);q[0]=m;s.err[n]=[0.,g]
    def control(s,t,dt,vx,wz):
        super().control(t,dt,vx,wz)
        for n,q in s.steer.items():
            m=q[0];a=m.GetMotorAngle();w=m.GetMotorAngleDt();e=q[2]-a;s.err[n][0]=e;s.err[n][1].SetSetpoint(max(-s.SLIP,min(s.SLIP,400*e-4*w)),t)
            if s.HELP:
                sd=1 if n[1]=='L' else -1;h=s.wh[n];dv=-sd*max(-3.,min(3.,12*e))*.118/.203;u=max(-s.CAP,min(s.CAP,h[3]+50*dv));h[1].SetSetpoint(u,t)
DT=float(os.environ.get('DT','5e-4'));TL=[]
def go(kind,a=''):
    slope=0;obs=();mu=.7;T=5.;plan=track(.5);zz=.002;C_=Car
    if kind=='框架': C_=FCar;obs,mu,T,zz={'平':((),.7,3.,.002),'坎':(LOG,.7,11.,.002),'碎石':(field(2,.2),.6,11.,.002),'台阶':([(0,0,.1,2.6,3.,.2)],.7,6.3,.202),'石头':([(2.,.5,.1,.4,.5,.2)],.7,4.,.002)}[a];plan=track(1. if a=='石头' else .5)
    if kind=='停车': slope=float(a[1:]);mu=.7;T=7.;plan=track(.5)
    if kind=='转向': C_=SCar if 'SLIP' in os.environ else Car;obs,mu,T,zz,slope={'坎':(LOG,.7,15.,.002,0),'碎石':(field(4,.15),.6,16.,.002,0),'坡':((),.8,6.,.002,20)}[a]
    y,m=system(mu=mu);car=C_(y,m,z0=zz);box(y,m,0,0,-.25,60,60,.5);[box(y,m,*o) for o in obs];J={};U={};G=9.81;st=[];pos=[];n=int(T/DT);t0=time.time();x1=None
    for i in range(n):
        t=i*DT;p,R=car.pose();yaw=math.atan2(R[1,0],R[0,0]);g=min(1,t/.6)
        if i%10==0: vx,wz=plan(t,p[0],p[1],yaw)
        s_=math.radians(slope)*(-1 if kind=='停车' else 1);y.SetGravitationalAcceleration(V(-G*math.sin(s_*g),0,-G*math.cos(s_*g)))      # 停车：车头朝下坡
        dead=kind=='停车' and t>2.5
        if dead and a[0]=='叉': A_=math.atan2(K['XF'],.36);car.want=dict(fL=-A_,fR=A_,rL=A_,rR=-A_);vx,wz=.0,0.
        car.control(t,DT,vx,wz);car.stop(DT)
        if dead:
            for q in car.wh.values(): q[1].SetSetpoint(-float(os.environ.get('SHORT','0'))*q[0].GetMotorAngleDt(),t);q[2]=0.
            if x1 is None: x1=p.copy()
        y.DoStepDynamics(DT)
        if t>.8:
            if kind=='框架' and i%2==0:
                for k,v in car.joints().items(): w=J.get(k,(0,0,0));J[k]=tuple(max(x_,y_) for x_,y_ in zip(v,w))
                q_=car.stress();TL.append((round(t,2),max(v[0] for k,v in q_.items() if '车架' in k),np.linalg.norm(react(car.links['拉杆L'])[0])))
                for k,v in q_.items():
                    if v[0]>U.get(k,(0,))[0]: U[k]=v
                for k,l in car.links.items():
                    if 'SK40螺丝' in k: f=react(l);J['弯'+k]=tuple(np.round(np.maximum(J.get('弯'+k,(0,0,0)),np.abs(f[1])),1));w=J.get(k,(0,0,0));J[k]=(max(w[0],np.linalg.norm(f[1])),max(w[1],np.linalg.norm(f[0][:2])),max(w[2],abs(f[0][2])))
            if kind=='转向': st.append([abs(car.err[n][0])*57.3 for n in car.steer] if hasattr(car,'err') else [abs(q[0].GetMotorTorque()) for q in car.steer.values()])
            if kind=='停车' and i%200==0: pos.append((round(t,1),round(p[0]-(x1[0] if x1 is not None else p[0]),2)))
        if abs(R[2,2])<.4: print('翻了',t);break
    if kind=='框架':
        E=np.array(TL);print('  每半秒 车架最大/拉杆力',[(float(E[k,0]),round(float(E[k:k+500,1].max()),2),round(float(E[k:k+500,2].max()))) for k in range(0,len(E),max(1,int(.25/DT)))][:26]);print(a,'车架应力',{k:f'{v[0]*100:.0f}%' for k,v in sorted(U.items(),key=lambda q:-q[1][0]) if '车架' in k});print('  接头 弯/扭/拉',[(k,*np.round(v).astype(int).tolist()) for k,v in sorted(((k,v) for k,v in J.items() if k[0]!='弯'),key=lambda q:-q[1][0])[:7]]);print('  SK40螺丝处弯矩 xyz',{k:v for k,v in J.items() if k[0]=='弯'});print('  扭最大',[(k,*np.round(v).astype(int).tolist()) for k,v in sorted(((k,v) for k,v in J.items() if k[0]!='弯'),key=lambda q:-q[1][1])[:3]]);print('  其余最弱',[(k,f'{v[0]*100:.0f}%') for k,v in sorted(U.items(),key=lambda q:-q[1][0])[:4]])
    if kind=='停车': print(a,'断电后(秒,往下坡走了米)',[(q[0],q[1]) for q in pos if q[0]>=2.5][::3],'最后速度 %.2f 米/秒'%np.linalg.norm(A3(car.B['car'].GetPosDt())))
    if kind=='转向' and hasattr(car,'err'): S_=np.array(st);print(a,'打滑',car.SLIP,'帮',car.HELP,'方向歪多少度：平均',S_.mean(0).round(1),'超10度的时间',(S_>10).mean(0).round(2),'最大',S_.max(0).round(),'走到',np.round(p,2),'车头偏',round(math.degrees(yaw),1),flush=True);return
    if kind=='转向': S_=np.array(st);print(a,'转向轴要扛的扭矩 牛米 平均',S_.mean(0).round(1),'超过15的时间',(S_>15).mean(0).round(3),'超过30',(S_>30).mean(0).round(3),'最大',S_.max(0).round())
    print('  用时',round(time.time()-t0),flush=True)
go(*sys.argv[1:])
