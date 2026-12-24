"""每件的真实重量：按体积乘密度；买来的整件直接填。轮子出力按重量粗算"""
import json,numpy as np,collections
M=json.load(open('拆解动作.json',encoding='utf8'));Z=np.load('拆解缓存.npz')
KG=dict(tyre=0,axle=0,rim=3.4,servo=.16,nuc=.5,batt=2.6,brain=.1,pi=.06,rc=.25)
AL={'beam','ftube','top','down','rp','ep','long','post','cross','j_e','bar','jring','multi','horn','tube'};ST={'shaft','jshaft','dshaft','brg','rod','shim','ring45','ring20'}
D=collections.OrderedDict();T=0;C=np.zeros(3)
for i,(n,k,mv,s) in enumerate(M):
    t=Z[str(i)].astype('f8');v=np.einsum('ij,ij->i',t[:,0],np.cross(t[:,1],t[:,2]))/6;V=abs(v.sum())*1e-6;c=(v[:,None]*t.sum(1)/4).sum(0)/v.sum()
    st=k in ST or k[0] in 'bhn' and k[1:].isdigit() or k=='m3s';m=KG.get(k,V*(2.7 if k in AL else 7.85 if st else 1.2 if k=='pan' else 1.27*.75))      # 打印件按八成实心
    q=2 if s==1 else 1;T+=m*q;C+=m*q*np.array([c[0],0 if q==2 else c[1],c[2]]);D[k]=D.get(k,0)+m*q
T+=2.5+.4+.3;C+=3.2*np.array([0,0,350])          # 电线、主轴承、槽螺母和扎带
print('整车 %.1f 公斤  重心 前后 %.0f 高 %.0f 毫米'%(T,C[0]/T,C[2]/T));print({k:round(x,2) for k,x in sorted(D.items(),key=lambda q:-q[1])})
A=np.concatenate([Z[str(i)].reshape(-1,3) for i in range(len(M))]);print('长 %.0f 宽 %.0f 高 %.0f'%(np.ptp(A[:,0]),2*A[:,1].max(),A[:,2].max()))
for a in(0,10,15): print('松沙 %d 度 每轮约 %.1f 牛米'%(a,{0:6,10:12,15:14}[a]*T/95*127.5/191))
print('侧翻角 %.0f 度'%np.degrees(np.arctan(285/(C[2]/T))))
