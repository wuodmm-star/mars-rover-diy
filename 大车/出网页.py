"""大车模型 -> 3D查看/大车.html"""
import importlib.util,json,struct,base64,os,re,concurrent.futures as cf,numpy as np
H=os.path.dirname(os.path.abspath(__file__));os.chdir(os.path.join(H,'..','整车'))
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');b=load('b',os.path.join(H,'大车.py'));B={}
for k,L in b.groups().items():
    for i,(e,m) in enumerate(L): B.setdefault((k,m),[]).append(e)
def one(a):
    (w,m),es=a;out=f't_big_{w}_{m}.stl';s='\n'.join(f'_p{i} = {e}' for i,e in enumerate(es))+'\nall_x = _p0'+''.join(f' | add(_p{i})' for i in range(1,len(es)))+'\n'
    r=o.ev(f'big_{w}_{m}',s,'--out',out)
    if not os.path.exists(out): return (w,m),r[:500]
    d=open(out,'rb').read();os.remove(out);n=struct.unpack('<I',d[80:84])[0];T=np.frombuffer(d[84:],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))['v'].reshape(-1,3)
    u,ix=np.unique(np.round(T*25).astype(np.int16),axis=0,return_inverse=True);b64=lambda x:base64.b64encode(x.tobytes()).decode()
    return dict(g=w,m=m,p=b64(u.astype('<i2')),i=b64(ix.reshape(-1).astype('<u4'))),[n,T.min(0).round(),T.max(0).round()]
if __name__=='__main__':
    with cf.ThreadPoolExecutor(8) as e: R=list(e.map(one,B.items()))
    for d,x in R: print(d if isinstance(d,tuple) else (d['g'],d['m']),x if isinstance(x,str) else (x[0],*[list(map(int,q)) for q in x[1:]]))
    K=dict(PX=b.PX,PZ=b.PZ,BX=b.BX,BZ=b.BZ,DX=b.DX,DZ=b.DZ,EYE=b.EYE,LY=b.LY,XF=b.XF,XR=b.XR,YS=b.YS)
    os.chdir(H);t=open('3D查看/大车_页面.html',encoding='utf8').read()
    open('3D查看/大车.html','w',encoding='utf8').write(t.replace('/*DATA*/','const K='+json.dumps(K)+';\nconst PARTS=['+',\n'.join(json.dumps(d) for d,_ in R if isinstance(d,dict))+'];const SIM=[];'));print(os.path.getsize('3D查看/大车.html')//1024,'KB')
