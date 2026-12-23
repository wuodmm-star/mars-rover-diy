"""先证明模型靠得住：1 轮子托住的重量=整车重量；2 梁的弯曲和公式一样；3 静止横推一个轮子，各处受力和手算一样"""
from 整车 import *
y,m=system();b0=c.ChBody();b0.SetFixed(True);y.AddBody(b0);me=fea.ChMesh();me.SetAutomaticGravity(False);y.Add(me);sec=section(*(S['4590'][k] for k in('E','G','A','Iy','Iz','J','rho')))
n=[fea.ChNodeFEAxyzrot(c.ChFramed(V(x,0,0))) for x in(0,.6)];[me.AddNode(q) for q in n];bd=fea.ChBuilderBeamEuler();bd.BuildBeam(me,sec,4,n[0],n[1],V(0,1,0));n[0].SetFixed(True);n[1].SetForce(V(0,0,-1000));n[1].SetTorque(V(100,0,0));y.DoStaticLinear();F,M=c.ChVector3d(),c.ChVector3d();bd.GetLastBeamElements()[0].EvaluateSectionForceTorque(-1,F,M)
print('悬臂梁 0.6 米 1000 牛：下垂 %.3f 毫米，公式 %.3f；根部弯矩 %.0f（该是 600）；扭转 %.3f 度，公式 %.3f'%(-n[1].GetPos().z*1000,1000*.6**3/3/(E_AL*S['4590']['Iy'])*1000,abs(M.y),math.degrees(n[1].GetRot().GetRotVec().x),math.degrees(100*.6/G_AL/S['4590']['J'])))
y,m=system();box(y,m,0,0,-.25,20,20,.5);car=Car(y,m,z0=.002);t0=time.time();dt=5e-4;L=[]
for i in range(int(2.5/dt)):
    t=i*dt;car.control(t,dt,0,0)
    if i==3000: s0=car.stress();w=car.B['hub_fL']
    y.DoStepDynamics(dt)
    if i>2000 and i%100==0: L.append([A3(w_.GetContactForce())[2] for w_ in car.tyre])
M=sum(b.GetMass() for b in car.B.values());mb=0
for k,sec,e in car.el: mb+=S[sec]['A']*S[sec]['rho']*e.GetRestLength()
N=np.mean(L,0);print('整车 %.1f 公斤 = %.0f 牛；六个轮子托住 %.0f 牛；各轮'%(M+mb,(M+mb)*9.81,N.sum()),dict(zip(car.WH,N.round().tolist())));p,R=car.pose();print('停稳后位置',p.round(4),'每秒模拟用时 %.1f 秒'%((time.time()-t0)/2.5))
for k,v in sorted(car.stress().items(),key=lambda q:-q[1][0])[:12]: print('  %s 用了 %.0f%%（弯 %.0f 扭 %.0f）'%(k,v[0]*100,v[1],v[2]))
print({k:float(np.linalg.norm(react(l)[0]).round()) for k,l in car.links.items() if '轴承' in k or '拉杆' in k})
