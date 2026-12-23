"""拆解数据.js（零件）+ 真实模拟/结果/*.json（真实模拟/跑.py 在 Ubuntu 电脑上算的）-> 3D查看/大车运行.html。零件改了先跑 出拆解.py"""
import importlib.util,json,os
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b);R=lambda f:open(f,encoding='utf8').read()
t=R('3D查看/拆开看_页面.html');KI,_=json.JSONDecoder().raw_decode(t[t.index('const KI=')+9:]);P=R('3D查看/拆解数据.js').split(';\nconst STEPS=')[0]
K={k:getattr(b,k) for k in('PX','PZ','BX','BZ','DX','EYE','LY','XF','XR','YS','YR','MAGZ','YW','YWM','R')}
import numpy as np,base64
SHOW=[('错开的坎','左右错开的坎'),('碎石地15厘米','碎石地'),('沿围栏走松沙','沿围栏走松沙'),('松沙原地转圈','松沙里原地转圈'),('正面冲20厘米石头 每秒1米','快速冲上 20 厘米石头'),('掉下20厘米台阶','掉下 20 厘米台阶'),('横着滑撞石坎 每秒1米','横着撞石坎')]
b6=lambda a,t:base64.b64encode(np.asarray(a).astype(t).tobytes()).decode();SIM=[]
for f,n in SHOW:
    d=json.load(open(f'真实模拟/结果/结果_{f}.json',encoding='utf8'));A=np.array(d['log']);q=dict(name=n,hz=d['hz'],n=len(A),w=A.shape[1],d=b6(A,'<f4'),box=d['box'],col=d['列'],sink=d['陷进沙里毫米'])
    if d.get('hill'): h=d['hill'];q['hill']=dict(x0=h['x0'],y0=h['y0'],d=h['d'],nx=h['nx'],ny=h['ny'],z=b6(np.array(h['z']).ravel()*1e4,'<i2'),t=b6(np.array(h['t']).ravel(),'<i2'))
    SIM.append(q)
D='const K='+json.dumps(K)+';\nconst NAMES='+json.dumps({k:[v[0],v[2]] for k,v in KI.items()},ensure_ascii=False)+';\n'+P+';\nconst SIM='+json.dumps(SIM,ensure_ascii=False)+';'
open('3D查看/大车运行.html','w',encoding='utf8').write(R('3D查看/大车运行_页面.html').replace('/*DATA*/',D));print(os.path.getsize('3D查看/大车运行.html')//1024,'KB')
