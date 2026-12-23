from 整车 import *
y,m=system();box(y,m,0,0,-.25,20,20,.5);car=Car(y,m,z0=float(os.environ.get('Z','.5')));dt=float(os.environ.get('DT','5e-4'))
for i in range(120):
    car.control(i*dt,dt,0,0);y.DoStepDynamics(dt)
    v={k:np.linalg.norm(A3(b.GetPosDt())) for k,b in car.B.items()};n={k+str(j):np.linalg.norm(A3(q.GetPosDt())) for k,L in car.nodes.items() for j,q in enumerate(L)}
    if i in(20,38) or 40<=i<62 and i%2==0 or max(v.values())>5 or not np.isfinite(sum(v.values())): print(i,'身体',sorted(v.items(),key=lambda q:-np.nan_to_num(q[1],nan=1e9))[:3],'节点',sorted(n.items(),key=lambda q:-np.nan_to_num(q[1],nan=1e9))[:3],'轮下力',[round(A3(w.GetContactForce())[2]) for w in car.tyre],'扭矩',max(abs(q[3]) for q in car.wh.values()))
    if not np.isfinite(sum(v.values())) or max(v.values())>50: break
for i in range(1):
    bad=[(k,b.GetMass(),A3(b.GetInertiaXX())) for k,b in car.B.items() if min(A3(b.GetInertiaXX()))<=0 or min(np.linalg.eigvalsh(np.diag(A3(b.GetInertiaXX()))+np.array([[0,b.GetInertiaXY().x,b.GetInertiaXY().y],[b.GetInertiaXY().x,0,b.GetInertiaXY().z],[b.GetInertiaXY().y,b.GetInertiaXY().z,0]])))<=0]
    print('坏惯量',bad)
