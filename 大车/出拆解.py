"""大车每个零件导出 -> 3D查看/拆解数据.js（网页用）和 拆解缓存.npz（检查穿模用）"""
import importlib.util,json,struct,base64,os,sys,concurrent.futures as cf,numpy as np
H=os.path.dirname(os.path.abspath(__file__));os.chdir(os.path.join(H,'..','整车'))
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');b=load('b',os.path.join(H,'大车.py'));P,STEPS=b.parts()
def one(a):
    i,e=a;out=f't_lj{i}.stl';r=o.ev(f'lj{i}',f'all_x = {e}\n','--out',out)
    if not os.path.exists(out): return i,None,r[:300]
    d=open(out,'rb').read();os.remove(out);T=np.frombuffer(d[84:],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))['v'].astype('f8');return i,T,''
if __name__=='__main__':
    with cf.ThreadPoolExecutor(10) as e: R=list(e.map(one,[(i,p[2]) for i,p in enumerate(P)]))
    bad=[(P[i][0],m) for i,T,m in R if T is None]
    if bad: print('失败',bad[:3]);sys.exit(1)
    os.chdir(H);np.savez_compressed('拆解缓存.npz',**{str(i):T.astype('f4') for i,T,_ in R});D=[];b64=lambda x:base64.b64encode(x.tobytes()).decode()
    for (i,T,_),(n,k,_e,m,g,s,mv) in zip(R,P):
        V=T.reshape(-1,3);c=(V.min(0)+V.max(0))/2;u,ix=np.unique(np.round((V-c)*30).astype(np.int16),axis=0,return_inverse=True)
        D.append(dict(k=k,m=m,g=g,s=s,mv=mv,c=[round(float(q),2) for q in c],z=[round(float(q),1) for q in V.max(0)-V.min(0)],p=b64(u.astype('<i2')),i=b64(ix.reshape(-1).astype('<u2')),n=len(T)));assert len(u)<65536
    open('3D查看/拆解数据.js','w',encoding='utf8').write('const PT='+json.dumps(D,separators=(',',':'))+';\nconst STEPS='+json.dumps(STEPS,ensure_ascii=False)+';\n');print(len(D),'件',sum(d['n'] for d in D),'面',os.path.getsize('3D查看/拆解数据.js')//1024,'KB')
    import subprocess;print(subprocess.run(['D:/anconda/envs/pytorch/python.exe','-X','utf8','线束.py'],capture_output=True,text=True,encoding='utf8',check=True).stdout)      # 零件改了就重新查一遍线
    t=open('3D查看/拆开看_页面.html',encoding='utf8').read();open('3D查看/大车拆开看.html','w',encoding='utf8').write(t.replace('/*DATA*/',open('3D查看/拆解数据.js',encoding='utf8').read()).replace('/*WIRE*/',open('线束数据.json',encoding='utf8').read()))
