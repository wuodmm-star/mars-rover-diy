"""试画版每个零件导出 -> 3D查看/拆解数据.js（网页用）和 拆解缓存.npz（检查穿模用）"""
import importlib.util,json,struct,base64,os,sys,concurrent.futures as cf,numpy as np
H=os.path.dirname(os.path.abspath(__file__));os.chdir(H)
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
b=load('b','小车拆解.py');o=b.o;HD=o.v.header();P,STEPS=b.parts(),b.STEPS
def one(a):
    i,e=a;out=f't_qc{i}.stl';r=o.ev(f'qc{i}',HD+f'\nall_x = {e}\n','--out',out)
    if not os.path.exists(out): return i,None,r[:300]
    d=open(out,'rb').read();os.remove(out);T=np.frombuffer(d[84:],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))['v'].astype('f8');return i,T,''
if __name__=='__main__':
    with cf.ThreadPoolExecutor(10) as e: R=list(e.map(one,[(i,p[2]) for i,p in enumerate(P)]))
    bad=[(P[i][0],m) for i,T,m in R if T is None]
    if bad: print('失败',bad[:3]);sys.exit(1)
    P=b.finish(P,[T for _,T,_ in sorted(R,key=lambda q:q[0])]);K=o.v.S;R=[(i,T*K,m) for i,T,m in R];P=[(*p[:6],[(x,y,tuple(round(q*K,1) for q in w)) for x,y,w in p[6]]) for p in P];json.dump([[p[0],p[1],p[6],p[5]] for p in P],open('拆解动作.json','w',encoding='utf8'),ensure_ascii=False);np.savez_compressed('拆解缓存.npz',**{str(i):T.astype('f4') for i,T,_ in R});D=[];b64=lambda x:base64.b64encode(x.tobytes()).decode()
    for (i,T,_),(n,k,_e,m,g,s,mv) in zip(R,P):
        V=T.reshape(-1,3);c=(V.min(0)+V.max(0))/2;u,ix=np.unique(np.round((V-c)*30).astype(np.int16),axis=0,return_inverse=True)
        D.append(dict(a=n,k=k,m=m,g=g,s=s,mv=mv,c=[round(float(q),2) for q in c],z=[round(float(q),1) for q in V.max(0)-V.min(0)],p=b64(u.astype('<i2')),i=b64(ix.reshape(-1).astype('<u2')),n=len(T)));assert len(u)<65536
    open('3D查看/拆解数据.js','w',encoding='utf8').write('const PT='+json.dumps(D,separators=(',',':'))+';\nconst KN='+json.dumps({q:round(getattr(o.v,q)*K,3) for q in('PX','PZ','BX','BZ','DX','LY','EYE','XF','XR','YR','YG','YW','WR')}|{'TLT':o.v.TLT,'ZS':round((o.v.ZP+o.v.WR)*K,3)})+';\nconst STEPS='+json.dumps(STEPS,ensure_ascii=False)+';\n');print(len(D),'件',sum(d['n'] for d in D),'面',os.path.getsize('3D查看/拆解数据.js')//1024,'KB')
    t=open('3D查看/分步拆_页面.html',encoding='utf8').read();open('3D查看/小米轮车拆开看.html','w',encoding='utf8').write(t.replace('/*DATA*/',open('3D查看/拆解数据.js',encoding='utf8').read()).replace('/*WIRE*/','{"L":[],"clip":[]}'))
