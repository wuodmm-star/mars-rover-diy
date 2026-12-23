"""把真实模型按会动的部位分块，压成网页用的数据 -> 3D查看/模型数据.js"""
import importlib.util,json,struct,base64,os,re,concurrent.futures as cf
import numpy as np
def load(n,f):
    s=importlib.util.spec_from_file_location(n,f);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
o=load('o','出件.py');v=o.v;g=v.groups();B={}
STEER=v.STEER+['cap']
for k in g:
    for n,e,m in g[k]:
        w=k
        if n in('nuc','batt','board','brain','pi','rc1','rc2','rc3'): m={'nuc':'black','batt':'red'}.get(n,'pcb' if n[:2]!='rc' and n!='pi' else 'red')
        if n.startswith('pan'): w='pan'
        elif n[2:] in('housing','tower','servo'): w='top_'+n[0]
        elif n[:2] in('f_','r_') and (n[2:] in STEER or n[2:5]=='leg'): w='steer_'+n[0]
        B.setdefault((w,m),[]).append(e)
for n,e,m in v.linkage(0):
    if n.startswith('bar') or n=='dtop': B.setdefault(('bar',m),[]).append(e)
os.makedirs('3D查看',exist_ok=True)
def one(a):
    (w,m),es=a;out=f't_{w}_{m}.stl';b=[]
    s=v.header()+'\n'.join(f'_p{i} = {e}' for i,e in enumerate(es))+'\nall_x = _p0'+''.join(f' | add(_p{i})' for i in range(1,len(es)))+'\n'
    r=o.ev(f'w_{w}_{m}',s,'--out',out);d=open(out,'rb').read();os.remove(out)
    n=struct.unpack('<I',d[80:84])[0];assert len(d)==84+50*n,(w,m,'不是二进制STL')
    T=np.frombuffer(d[84:],dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]))['v'].reshape(-1,3)
    Q=np.round(T*40).astype(np.int16)
    u,ix=np.unique(Q,axis=0,return_inverse=True);ix=ix.reshape(-1)
    b64=lambda x:base64.b64encode(x.tobytes()).decode()
    return dict(g=w,m=m,p=b64(u.astype('<i2')),i=b64(ix.astype('<u4'))),n,len(es),[T.min(0).round(),T.max(0).round()]
if __name__=='__main__':
    with cf.ThreadPoolExecutor(8) as e: R=list(e.map(one,B.items()))
    for d,n,k,bb in R: print(d['g'],d['m'],k,'件',n,'面',*[list(map(int,x)) for x in bb])
    K=dict(PX=v.PX,PZ=v.PZ,BX=v.BX,BZ=v.BZ,DX=v.DX,DZ=v.DZ,EYE=v.EYE,LY=v.LY,XF=v.XF,XR=v.XR,YS=v.YS)
    open('3D查看/模型数据.js','w',encoding='utf8').write('const K='+json.dumps(K)+';\nconst PARTS=[\n'+',\n'.join(json.dumps(d) for d,*_ in R)+'];\n')
    print(sum(n for _,n,*_ in R),'面',os.path.getsize('3D查看/模型数据.js')//1024,'KB')
