"""把几段模拟录成 3D 网页能放的数据 -> ../整车/3D查看/模拟数据.js"""
import importlib.util,os,json,math,numpy as np
from concurrent.futures import ProcessPoolExecutor
H=os.path.dirname(os.path.abspath(__file__))
def load():
    s=importlib.util.spec_from_file_location('sim',os.path.join(H,'行驶模拟.py'));m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def one(k):
    m=load()
    if k==0: ob=m.STEP(.15);r=m.drive('翻 15 厘米台阶',.7,.05,obs=ob,T=16,vel=3.,goal=1.9,rec=20)
    if k==1: ob=m.field(2,.1);r=m.drive('过碎石坑洼',.6,.12,obs=ob,T=30,vel=4.,goal=6.,rec=20)
    if k==2: ob=[];r=m.drive('走起伏沙地',.6,.15,hills=(3,.25,.8),T=30,vel=4.,goal=6.5,rec=20)
    d=dict(name=r['name'],ok=r['ok'],log=[[round(q,3) for q in f] for f in r['log']],box=[[round(q,3) for q in b] for b in ob])
    if k==2:
        x,y,Z=m.LASTZ;a=(x>-1.6)&(x<8.4);b=abs(y)<1.6;d['hill']=dict(x0=round(float(x[a][0]),3),y0=round(float(y[b][0]),3),d=.1,z=[[round(float(q)*1000) for q in row[::2]] for row in Z[a][:,b][::2]])
    return d
if __name__=='__main__':
    with ProcessPoolExecutor(3) as e: R=list(e.map(one,range(3)))
    f=os.path.join(H,'..','整车','3D查看','模拟数据.js');open(f,'w',encoding='utf8').write('const SIM='+json.dumps(R,ensure_ascii=False,separators=(',',':'))+';\n')
    print([(d['name'],d['ok'],len(d['log'])) for d in R],os.path.getsize(f)//1024,'KB')
