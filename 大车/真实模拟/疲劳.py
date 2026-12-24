"""跑多少公里会裂：记下梁、轴同一点上带正负号的应力，数来回次数（雨流），按欧洲规范的疲劳等级累加。python 疲劳.py 场景名"""
from 跑 import *
# 名字: (哪种梁段, 等级=能来回 200 万次的应力幅 MPa, 斜率)。铝按“打了孔”，钢轴按“有键槽/台阶”，方管按“打了孔”
CLS={'后梁':(56,4.),'斜梁':(56,4.),'平衡杆':(56,4.),'轮轴':(71,3.),'转向轴':(90,3.),'腿':(90,3.),'主轴':(90,3.),'平衡杆轴':(90,3.)}
def rain(x):      # 四点法雨流，返回每个来回的幅度
    x=np.asarray(x);d=np.diff(x);k=np.r_[True,d[1:]*d[:-1]<0,True];p=x[k] if len(k)==len(x) else x;S=[];out=[]
    for v in p:
        S.append(v)
        while len(S)>=4:
            a,b,c_,e=S[-4:];r=abs(b-c_)
            if r<=abs(a-b) and r<=abs(c_-e): out.append(r);del S[-3:-1]
            else: break
    return np.r_[out,np.abs(np.diff(S))*1.]      # 剩下的半个来回当一个算，偏保守
def dmg(r,C,m): r=np.asarray(r);r=r[r>.35*C];return float(np.sum((r/C)**m)/2e6)      # 小于 0.35 倍等级的不计
def run2(name):
    q=SC[name];soil=q.get('soil');y,m=system(mu=q.get('mu',.7));car=Car(y,m,z0=q.get('z0',.002)+(.005 if soil else 0));G=9.81;a=math.radians(q.get('slope',0))
    if soil:
        L=8.;te=veh.SCMTerrain(y);te.SetSoilParameters(soil['Kphi'],soil['Kc'],soil['n'],soil['co'],soil['phi'],soil['j'],2e8,3e4);te.SetReferenceFrame(c.ChCoordsysd(V(L/2-1.3,0,0),c.QUNIT));te.Initialize(L,3.2,.03)
        for w in car.tyre: te.AddActiveDomain(w,V(0,0,0),V(.5,.5,.5))
    else: box(y,m,0,0,-.25,30,30,.5)
    for o in q.get('obs',()): box(y,m,*o)
    H_=[];x0=None;ax=[2*math.pi*j/8 for j in range(4)];nm=[]
    for i in range(int(q['T']/float(os.environ.get('SPD','1'))/DT)):
        t=i*DT;p,R=car.pose();yaw=math.atan2(R[1,0],R[0,0])
        if i%10==0: vx,wz=q['plan'](t,p[0],p[1],yaw)
        g=min(1,t/.6);y.SetGravitationalAcceleration(V(-G*math.sin(a*g),0,-G*math.cos(a*g)));car.control(t,DT,vx,wz);car.stop(DT)
        if soil: te.Synchronize(t)
        y.DoStepDynamics(DT)
        if soil: te.Advance(DT)
        if t<1.6: x0=p.copy();continue
        if i%4==0:
            row=[];nm=[]
            for k,(n,sec,e) in enumerate(car.el):
                s_=S[sec]
                for eta in(-1,1):
                    F,M=c.ChVector3d(),c.ChVector3d();e.EvaluateSectionForceTorque(eta,F,M)
                    for j,b_ in enumerate(ax): row.append((F.x/s_['A']+M.y/s_['Wy']*math.cos(b_)+M.z/s_['Wz']*math.sin(b_))/1e6);nm.append((n,k,eta,j))
                    row.append(M.x/s_['Wt']/1e6*1.73);nm.append((n,k,eta,'扭'))
            for n,l in car.links.items():
                if '轮轴根' in n:
                    f_,m_=react(l);W=math.pi*AXLE**3/32*.85
                    for j,b_ in enumerate(ax): row.append((m_[0]*math.cos(b_)+m_[2]*math.sin(b_))/W/1e6);nm.append((n,0,0,j))
            H_.append(row)
    A=np.array(H_);km=np.linalg.norm(p[:2]-x0[:2])/1000;B={}
    for j,q_ in enumerate(nm):
        n=q_[0];b=n.rstrip('LR').rstrip('frm') if n[:2]!='后梁' else '后梁';b='轮轴' if b.startswith('轮轴') else '腿' if b.startswith('腿') else b;C,m_=CLS[b];r=rain(A[:,j]);d=dmg(r,C,m_)/km
        if d>=B.get(b,(-1,))[0]: B[b]=(d,q_,round(float(r.max()),1),int((r>.35*C).sum()))
    print(name,'走了 %.1f 米'%(km*1000));json.dump({k:v[0] for k,v in B.items()},open(f'疲劳_{name}.json','w'),ensure_ascii=False)
    for k,(d,q_,r,n) in sorted(B.items(),key=lambda z:-z[1][0]): print('  %s 每公里损伤 %.2e = 能走 %s 公里 | 最大来回 %s MPa 有效次数 %d | %s'%(k,d,'%.0f'%(1/d) if d>0 else '不限',r,n,q_))
run2(sys.argv[1])
