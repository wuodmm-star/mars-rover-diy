"""跑一个场景，结果存 结果_场景名.json。用法：python 跑.py 场景名"""
from 整车 import *
Fq=int(os.environ.get('HZ','30'));DT=float(os.environ.get('DT','1e-3'));TAG=os.environ.get('TAG','')
def field(seed,h,n=60):
    r=np.random.default_rng(seed);L=[]
    for _ in range(n): a,b=r.uniform(.15,.5,2);q=r.uniform(.03,h);L.append((r.uniform(.9,7.5),r.uniform(-.8,.8),q/2,a,b,q))
    return L
def track(sp,path=lambda x:0.):
    sp=sp*float(os.environ.get('SPD','1'))
    def f(t,x,y,yaw): q=path(x+.5);e=q-y;w=max(-.6,min(.6,1.3*e))-yaw;k=max(-.9,min(.9,2.2*w));u=sp*max(0,min(1,(t-.8)/.8));return u,u*k
    return f
def spin(w,t0=1.,ts=4.5):          # 先把腿打斜（t0 到 ts），再原地转
    def f(t,x,y,yaw): return (0,0) if t<t0 else (0,.002) if t<ts else (0,w*min(1,(t-ts)/.6))
    return f
stop=lambda t,x,y,yaw:(0,0)
LOG=[(x,y,h/2,l,w_,h) for x,y,l,w_,h in((1.6,.42,.55,.62,.12),(2.75,-.42,.55,.62,.12),(3.9,.42,.55,.62,.12),(5.05,-.42,.55,.62,.12),(6.5,0,1.,1.6,.12))]
CURB=[(0,.80,.075,3.,.4,.15)]      # 左边 15 厘米高的石坎，离轮子外侧 1.5 厘米
SOFT=dict(Kphi=8e5,Kc=500.,n=1.1,co=500.,phi=29.,j=.02);HARD=dict(Kphi=1.53e6,Kc=990.,n=1.1,co=1040.,phi=30.,j=.015)      # 很松的风积沙 / 普通干沙
SC={'错开的坎':dict(T=17,plan=track(.5),obs=LOG),'碎石地15厘米':dict(T=17,mu=.6,plan=track(.45),obs=field(4,.15)),'碎石地20厘米':dict(T=17,mu=.6,plan=track(.45),obs=field(2,.20)),
 '正面冲20厘米石头 每秒0.5米':dict(T=6,plan=track(.5),obs=[(1.5,.5,.1,.4,.5,.2)]),'正面冲20厘米石头 每秒1米':dict(T=5,plan=track(1.),obs=[(2.,.5,.1,.4,.5,.2)]),
 '掉下20厘米台阶':dict(T=7,plan=track(.5),obs=[(0,0,.1,2.6,3.,.2)],z0=.202),'横着滑撞石坎 每秒0.5米':dict(T=2.5,plan=stop,obs=CURB,mu=.3,kick=.55),'横着滑撞石坎 每秒1米':dict(T=2.5,plan=stop,obs=CURB,mu=.3,kick=1.05),
 '原地转圈 硬地':dict(T=12,mu=.8,plan=spin(.8)),'原地转圈 轮子顶着石头':dict(T=9,mu=.8,plan=spin(.8),obs=[(.62,.86,.1,.3,.3,.2),(-.62,-.86,.1,.3,.3,.2)]),
 '沿围栏走松沙':dict(T=13,plan=track(.5,lambda x:.25*math.sin(x*.9)),soil=SOFT),'平地松沙':dict(T=10,plan=track(.55),soil=SOFT),'平地干沙':dict(T=10,plan=track(.55),soil=HARD),'沙坡10度':dict(T=9,plan=track(.5),soil=SOFT,slope=10),'沙坡15度':dict(T=9,plan=track(.5),soil=SOFT,slope=15),'沙坡20度':dict(T=9,plan=track(.5),soil=SOFT,slope=20),
 '横走沙坡15度':dict(T=9,plan=track(.5),soil=SOFT,side=15),'松沙原地转圈':dict(T=12,plan=spin(.7),soil=SOFT)}
CB={'主轴':17800,'转向':11300,'关节':11300,'平衡杆':7850}
def run(name):
    q=SC[name];soil=q.get('soil');y,m=system(mu=q.get('mu',.7));a,b=math.radians(q.get('slope',0)),math.radians(q.get('side',0));G=9.81
    car=Car(y,m,z0=q.get('z0',.002)+(.005 if soil else 0),extra=q.get('extra',0.))
    if soil:
        L=8.;te=veh.SCMTerrain(y);te.SetSoilParameters(soil['Kphi'],soil['Kc'],soil['n'],soil['co'],soil['phi'],soil['j'],2e8,3e4);te.SetReferenceFrame(c.ChCoordsysd(V(L/2-1.3,0,0),c.QUNIT));te.Initialize(L,3.2,.03)
        for w in car.tyre: te.AddActiveDomain(w,V(0,0,0),V(.5,.5,.5))
    else: box(y,m,0,0,-.25,30,30,.5)
    for o in q.get('obs',()): box(y,m,*o)
    SN=sorted(car.stress())+[k for k in car.links if '轮轴根' in k or '转向下轴承' in k];n=int(q['T']/float(os.environ.get('SPD','1'))/DT);U={};BR={};SP={};MA={};Fp=np.zeros(3);buf=[];rec=[];FP={};sink=0;t0=time.time();slip=[];AX=(0,'');PK={};gx,gy=np.arange(-1.2,6.6,.04),np.arange(-1.2,1.201,.04);TT=np.full((len(gx),len(gy)),-1);kick=q.get('kick')
    for i in range(n):
        t=i*DT;p,R=car.pose();yaw=math.atan2(R[1,0],R[0,0])
        if i%10==0: vx,wz=q['plan'](t,p[0],p[1],yaw)
        g=min(1,t/.6);y.SetGravitationalAcceleration(V(-G*math.sin(a*g),G*math.sin(b*g),-G*math.cos(a*g)*math.cos(b*g)))
        if kick and i==int(.8/DT):
            for o in car.B.values(): o.SetPosDt(V(0,kick,0))
            for _,_,e in car.el:
                for x in(e.GetNodeA(),e.GetNodeB()): x.SetPosDt(V(0,kick,0))
        car.control(t,DT,vx,wz);car.stop(DT)
        for z_ in car.stops:
            if abs(z_[7])>SP.get(z_[0],(0,))[0]: SP[z_[0]]=(round(abs(z_[7])),round(t,2))
            MA[z_[0][:-3]]=max(MA.get(z_[0][:-3],0),round(abs(math.degrees(z_[6])),1))
        if soil: te.Synchronize(t)
        y.DoStepDynamics(DT)
        if soil: te.Advance(DT)
        if soil:
            F=[]
            for w in car.tyre: f_,t_=c.ChVector3d(),c.ChVector3d();te.GetContactForceBody(w,f_,t_);F.append(A3(f_))
            F=np.array(F)
        else: F=np.array([A3(w.GetContactForce()) for w in car.tyre])
        buf.append(F);buf=buf[-max(1,int(.01/DT)):]
        if t<.79: continue
        A=np.abs(np.mean(buf,0));Fp=np.maximum(Fp,A.max(0))
        if i%2==0:
            st=car.stress()
            for k,v in st.items():
                PK[k]=max(PK.get(k,0),v[0])
                if v[0]>U.get(k,(0,))[0]: U[k]=(round(v[0],3),round(v[1],1),round(v[2],1),round(t,3))
            for k,l in car.links.items():
                if not('轴承' in k or '拉杆' in k or '轮轴根' in k) or '轮子轴承' in k: continue
                f_,m_=react(l)
                if '轮轴根' in k: v=math.hypot(m_[0],m_[2])/(math.pi*AXLE**3/32*.85)/1e6/300
                elif '拉杆' in k: v=np.linalg.norm(f_)/18000
                elif '关节' in k: v=(np.linalg.norm(f_)/2+math.hypot(m_[0],m_[1])/.117)/11300      # z 是转轴
                else: v=(math.hypot(f_[0],f_[1])+.5*abs(f_[2]))/[x for w_,x in CB.items() if k.startswith(w_)][0]
                PK[k]=max(PK.get(k,0),float(v))
                if v>BR.get(k,(0,))[0]: BR[k]=(round(float(v),3),round(t,3))
        if i%int(1/Fq/DT)==0:
            rel=lambda P_,Q_,ax:(P_.GetRot().GetConjugate()*Q_.GetRot());ang=lambda P_,Q_,j:float(2*math.atan2(*(lambda z:(A3(z.GetVector())[j],z.e0))(rel(P_,Q_,j))))
            B=car.B;cr=B['car'].GetRot();J=[ang(B['car'],B['arm'+s_],1) for s_ in 'LR']+[ang(B['arm'+s_],B['sad'+s_],1) for s_ in 'LR']
            J+=[ang(B['head_'+w+s_],car.nodes['腿'+w+s_][-1],2) for w,s_ in('fL','fR','rL','rR')]+[ang(B['hub_'+w],B['wheel_'+w],1) for w in('fL','fR','mL','mR','rL','rR')]+[ang(B['car'],car.nodes['平衡杆'][1],2)]
            st=car.stress();rec.append([*p,cr.e1,cr.e2,cr.e3,cr.e0,*J,*[car.wh[w][3] for w in('fL','fR','mL','mR','rL','rR')],*[A_[2] for A_ in np.mean(buf,0)],*[PK.get(k,0) for k in SN]]);PK={}
            if soil:
                for w in car.tyre:
                    P_=A3(w.GetPos());a_=w.GetRot().GetAxisY();h_=math.hypot(a_.x,a_.y);dx,dy=gx[:,None]-P_[0],gy[None]-P_[1];u_=(dx*a_.x+dy*a_.y)/h_;v_=(-dx*a_.y+dy*a_.x)/h_;TT[(TT<0)&(abs(u_)<.1)&(abs(v_)<.12)]=len(rec)
        if soil and i%50==0: sink=max(sink,*[K['R']-(A3(w.GetPos())[2]) for w in car.tyre])
        if abs(R[2,2])<.4 or not np.isfinite(p).all(): break
    ww=car.WH;rec=np.array(rec);v_=car.wh;out=dict(name=name,dt=DT,wall=WALL,t=round(t,2),走了=[round(float(x),2) for x in p],转了=round(math.degrees(yaw)),最大轮力=[round(float(x)) for x in Fp],陷进沙里毫米=round(float(sink)*1000),梁={k:v for k,v in sorted(U.items(),key=lambda x:-x[1][0])},接头={k:v for k,v in sorted(BR.items(),key=lambda x:-x[1][0])},顶死扭矩牛米=SP,最大转角=MA,用时=round(time.time()-t0),列=SN,功率瓦=round(float(np.mean((np.array(rec)[45:,22:28]*np.gradient(np.unwrap(np.array(rec)[:,15:21],axis=0),1/Fq,axis=0)[45:]).sum(1)))),hz=Fq,box=[list(map(float,o)) for o in q.get('obs',())],log=np.round(rec,4).tolist())
    if soil: Z=np.array([[te.GetHeight(V(x_,y_,1.)) for y_ in gy] for x_ in gx]);out['hill']=dict(x0=float(gx[0]),y0=float(gy[0]),d=.04,nx=len(gx),ny=len(gy),z=np.round(Z,4).tolist(),t=TT.tolist())
    json.dump(out,open(os.path.join(H,f'结果_{name}{TAG}.json'),'w',encoding='utf8'),ensure_ascii=False);print({k:v for k,v in out.items() if k not in('log','梁','接头','列','box','hill')});print('  ',list(out['梁'].items())[:5]);print('  ',list(out['接头'].items())[:4],flush=True)
if __name__=='__main__': run(sys.argv[1])
