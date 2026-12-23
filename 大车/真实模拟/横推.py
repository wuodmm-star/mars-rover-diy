"""车身夹死，不算重力，慢慢横推前轮/后轮 1776 牛，看模型和手算公式对不对得上"""
from 整车 import *
F=1776.
for w,z0 in(('rL',.1),('fL',.1)):
    y,m=system();y.SetGravitationalAcceleration(V(0,0,0));car=Car(y,m,z0=1.);car.B['car'].SetFixed(True);b=car.B['wheel_'+w];i_=b.AddAccumulator();dt=1e-3;X=K['XF'] if w[0]=='f' else K['XR'];M={}
    for i in range(1500):
        t=i*dt;f=F*min(1,t/.8);car.control(t,dt,0,0);b.EmptyAccumulator(i_);b.AccumulateForce(i_,V(0,f,0),V(X,K['YW'],1+z0),False);y.DoStepDynamics(dt)
        if i>=1300:
            for k,v in car.stress().items(): M.setdefault(k,[]).append(v)
    g={k:np.mean(v,0) for k,v in M.items()};T=F*(K['PZ']-z0)
    if w[0]=='r': print('后梁 扭剪 %.1f MPa，手算 %.1f'%(g['后梁L'][2],T/S['4590']['Wt']/1e6))
    else: T=abs(np.cross([X-K['BX'],K['YW']-K['YR'],z0-K['BZ']+K['JO']*0],[0,F,0])@np.array([r2,0,r2]));print('斜梁 扭剪 %.1f MPa，手算 %.1f'%(g['斜梁L'][2],T/S['4590']['Wt']/1e6))
    Mx=F*(K['R']-z0);print('  轮轴%s 弯 %.1f MPa，手算 %.1f；从轴承力反推 %.1f'%(w,g['轮轴'+w][1],Mx/S['axle']['Wy']/1e6,math.hypot(*react(car.links['轮轴根'+w])[1][[0,2]])/S['axle']['Wy']/1e6))
    print('  腿%s 弯 %.1f，手算 %.1f；转向轴 弯 %.1f，手算 %.1f'%(w,g['腿'+w][1],F*(K['PZ']+K['SB']-z0)/S['leg']['Wy']/1e6,g['转向轴'+w][1],F*(K['PZ']+K['ZL']-z0)/S['s30']['Wy']/1e6))
