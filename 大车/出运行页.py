"""拆解数据.js（零件）+ 运行数据.json（运行模拟.py 算的）-> 3D查看/大车运行.html。零件改了先跑 出拆解.py"""
import importlib.util,json,os
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
s=importlib.util.spec_from_file_location('b','大车.py');b=importlib.util.module_from_spec(s);s.loader.exec_module(b);R=lambda f:open(f,encoding='utf8').read()
t=R('3D查看/拆开看_页面.html');KI,_=json.JSONDecoder().raw_decode(t[t.index('const KI=')+9:]);P=R('3D查看/拆解数据.js').split(';\nconst STEPS=')[0]
K={k:getattr(b,k) for k in('PX','PZ','BX','BZ','DX','EYE','LY','XF','XR','YS','YR','MAGZ','YW','YWM','R')}
D='const K='+json.dumps(K)+';\nconst NAMES='+json.dumps({k:[v[0],v[2]] for k,v in KI.items()},ensure_ascii=False)+';\n'+P+';\nconst SIM='+R('运行数据.json')+';'
open('3D查看/大车运行.html','w',encoding='utf8').write(R('3D查看/大车运行_页面.html').replace('/*DATA*/',D));print(os.path.getsize('3D查看/大车运行.html')//1024,'KB')
